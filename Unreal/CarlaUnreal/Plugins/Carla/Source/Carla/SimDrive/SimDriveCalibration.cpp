// SimDrive (Robix Technologies): calibration of the real cockpit from inside the headset.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/SimDrive/SimDriveCalibration.h"
#include "Carla/SimDrive/SimDriveAnchor.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Math/RandomStream.h"
#include "Misc/DateTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include <util/ue-header-guard-end.h>

namespace
{
  /// Eigen-decomposition of a symmetric N x N matrix (N <= 4) by cyclic Jacobi rotations.
  /// A is destroyed; on return Values[i] / column i of Vectors are the eigenpairs (unsorted).
  template <int N>
  void JacobiEigen(double (&A)[N][N], double (&Values)[N], double (&Vectors)[N][N])
  {
    for (int I = 0; I < N; ++I)
    {
      for (int J = 0; J < N; ++J)
      {
        Vectors[I][J] = I == J ? 1.0 : 0.0;
      }
    }
    for (int Sweep = 0; Sweep < 60; ++Sweep)
    {
      double Off = 0.0;
      for (int P = 0; P < N; ++P)
      {
        for (int Q = P + 1; Q < N; ++Q)
        {
          Off += A[P][Q] * A[P][Q];
        }
      }
      if (Off < 1e-22)
      {
        break;
      }
      for (int P = 0; P < N; ++P)
      {
        for (int Q = P + 1; Q < N; ++Q)
        {
          if (FMath::Abs(A[P][Q]) < 1e-30)
          {
            continue;
          }
          const double Theta = (A[Q][Q] - A[P][P]) / (2.0 * A[P][Q]);
          const double T = (Theta >= 0 ? 1.0 : -1.0) / (FMath::Abs(Theta) + FMath::Sqrt(Theta * Theta + 1.0));
          const double C = 1.0 / FMath::Sqrt(T * T + 1.0);
          const double S = T * C;
          for (int K = 0; K < N; ++K)
          {
            const double Akp = A[K][P], Akq = A[K][Q];
            A[K][P] = C * Akp - S * Akq;
            A[K][Q] = S * Akp + C * Akq;
          }
          for (int K = 0; K < N; ++K)
          {
            const double Apk = A[P][K], Aqk = A[Q][K];
            A[P][K] = C * Apk - S * Aqk;
            A[Q][K] = S * Apk + C * Aqk;
          }
          for (int K = 0; K < N; ++K)
          {
            const double Vkp = Vectors[K][P], Vkq = Vectors[K][Q];
            Vectors[K][P] = C * Vkp - S * Vkq;
            Vectors[K][Q] = S * Vkp + C * Vkq;
          }
        }
      }
    }
    for (int I = 0; I < N; ++I)
    {
      Values[I] = A[I][I];
    }
  }

  /// Solves the 6x6 system M x = B (Gaussian elimination with partial pivoting).
  bool Solve6(double (&M)[6][6], double (&B)[6], double (&X)[6])
  {
    for (int C = 0; C < 6; ++C)
    {
      int Pivot = C;
      for (int R = C + 1; R < 6; ++R)
      {
        if (FMath::Abs(M[R][C]) > FMath::Abs(M[Pivot][C]))
        {
          Pivot = R;
        }
      }
      if (FMath::Abs(M[Pivot][C]) < 1e-12)
      {
        return false;
      }
      if (Pivot != C)
      {
        for (int K = 0; K < 6; ++K)
        {
          Swap(M[C][K], M[Pivot][K]);
        }
        Swap(B[C], B[Pivot]);
      }
      for (int R = C + 1; R < 6; ++R)
      {
        const double F = M[R][C] / M[C][C];
        for (int K = C; K < 6; ++K)
        {
          M[R][K] -= F * M[C][K];
        }
        B[R] -= F * B[C];
      }
    }
    for (int R = 5; R >= 0; --R)
    {
      double Sum = B[R];
      for (int K = R + 1; K < 6; ++K)
      {
        Sum -= M[R][K] * X[K];
      }
      X[R] = Sum / M[R][R];
    }
    return true;
  }

  double Cross2(const FVector2D &O, const FVector2D &A, const FVector2D &B)
  {
    return (A.X - O.X) * (B.Y - O.Y) - (A.Y - O.Y) * (B.X - O.X);
  }

  /// Convex hull, counter-clockwise (Andrew's monotone chain).
  TArray<FVector2D> ConvexHull(TArray<FVector2D> P)
  {
    P.Sort([](const FVector2D &A, const FVector2D &B) { return A.X < B.X || (A.X == B.X && A.Y < B.Y); });
    if (P.Num() < 3)
    {
      return P;
    }
    TArray<FVector2D> H;
    H.SetNum(2 * P.Num());
    int32 K = 0;
    for (int32 I = 0; I < P.Num(); ++I)
    {
      while (K >= 2 && Cross2(H[K - 2], H[K - 1], P[I]) <= 0)
      {
        --K;
      }
      H[K++] = P[I];
    }
    for (int32 I = P.Num() - 2, T = K + 1; I >= 0; --I)
    {
      while (K >= T && Cross2(H[K - 2], H[K - 1], P[I]) <= 0)
      {
        --K;
      }
      H[K++] = P[I];
    }
    H.SetNum(K - 1);
    return H;
  }

  /// Offsets a convex CCW polygon outward by D (each edge moved along its outer normal; vertices at
  /// the intersection of neighbouring offset edges).
  TArray<FVector2D> OffsetConvex(const TArray<FVector2D> &P, double D)
  {
    const int32 N = P.Num();
    if (N < 3 || FMath::Abs(D) < 1e-9)
    {
      return P;
    }
    TArray<FVector2D> Out;
    for (int32 I = 0; I < N; ++I)
    {
      const FVector2D &A = P[(I + N - 1) % N], &B = P[I], &C = P[(I + 1) % N];
      const FVector2D E1 = (B - A).GetSafeNormal(), E2 = (C - B).GetSafeNormal();
      const FVector2D N1(E1.Y, -E1.X), N2(E2.Y, -E2.X);  // outward for CCW
      const FVector2D Bisector = (N1 + N2).GetSafeNormal();
      const double CosHalf = FVector2D::DotProduct(Bisector, N1);
      Out.Add(B + Bisector * (D / FMath::Max(CosHalf, 0.2)));
    }
    return Out;
  }

  TArray<TSharedPtr<FJsonValue>> PointJson(const FVector &Cm)
  {
    return {MakeShared<FJsonValueNumber>(Cm.X / 100.0), MakeShared<FJsonValueNumber>(Cm.Y / 100.0),
            MakeShared<FJsonValueNumber>(Cm.Z / 100.0)};
  }

  bool ReadPoint(const TSharedPtr<FJsonValue> &Value, FVector &OutCm)
  {
    const TArray<TSharedPtr<FJsonValue>> *A = nullptr;
    if (!Value.IsValid() || !Value->TryGetArray(A) || A->Num() != 3)
    {
      return false;
    }
    OutCm = FVector((*A)[0]->AsNumber(), (*A)[1]->AsNumber(), (*A)[2]->AsNumber()) * 100.0;
    return true;
  }

  void ReadShapes(const TSharedPtr<FJsonObject> &Root, const TCHAR *Field, TArray<FSimDriveShape> &Out)
  {
    const TSharedPtr<FJsonObject> *Obj = nullptr;
    if (!Root->TryGetObjectField(Field, Obj))
    {
      return;
    }
    for (const auto &Entry : (*Obj)->Values)
    {
      const TArray<TSharedPtr<FJsonValue>> *Points = nullptr;
      if (!Entry.Value->TryGetArray(Points))
      {
        continue;
      }
      FSimDriveShape Shape{FString(Entry.Key), {}};
      for (const TSharedPtr<FJsonValue> &P : *Points)
      {
        FVector V;
        if (ReadPoint(P, V))
        {
          Shape.Points.Add(V);
        }
      }
      if (Shape.Points.Num() >= 3)
      {
        Out.Add(MoveTemp(Shape));
      }
    }
  }

  TSharedPtr<FJsonObject> ShapesJson(const TArray<FSimDriveShape> &Shapes)
  {
    TSharedPtr<FJsonObject> Obj = MakeShared<FJsonObject>();
    for (const FSimDriveShape &S : Shapes)
    {
      TArray<TSharedPtr<FJsonValue>> Points;
      for (const FVector &P : S.Points)
      {
        Points.Add(MakeShared<FJsonValueArray>(PointJson(P)));
      }
      Obj->SetArrayField(S.Name, Points);
    }
    return Obj;
  }
} // namespace

// ---------------------------------------------------------------------------------------------------
// math

bool SimDriveCalibrationMath::FitPlane(const TArray<FVector> &Points, FVector &Centroid, FVector &Normal)
{
  if (Points.Num() < 3)
  {
    return false;
  }
  Centroid = FVector::ZeroVector;
  for (const FVector &P : Points)
  {
    Centroid += P;
  }
  Centroid /= Points.Num();
  double C[3][3] = {};
  for (const FVector &P : Points)
  {
    const FVector D = P - Centroid;
    const double V[3] = {D.X, D.Y, D.Z};
    for (int I = 0; I < 3; ++I)
    {
      for (int J = 0; J < 3; ++J)
      {
        C[I][J] += V[I] * V[J];
      }
    }
  }
  double Values[3], Vectors[3][3];
  JacobiEigen<3>(C, Values, Vectors);
  int Min = 0, Max = 0;
  for (int I = 1; I < 3; ++I)
  {
    Min = Values[I] < Values[Min] ? I : Min;
    Max = Values[I] > Values[Max] ? I : Max;
  }
  // collinear: the two smallest spreads are both ~0
  double Middle = Values[0] + Values[1] + Values[2] - Values[Min] - Values[Max];
  if (Values[Max] <= 1e-9 || Middle < 1e-6 * Values[Max])
  {
    return false;
  }
  Normal = FVector(Vectors[0][Min], Vectors[1][Min], Vectors[2][Min]).GetSafeNormal();
  return !Normal.IsNearlyZero();
}

TArray<FVector> SimDriveCalibrationMath::CleanOpening(const TArray<FVector> &Raw, double MarginCm)
{
  FVector Centroid, Normal;
  if (!FitPlane(Raw, Centroid, Normal))
  {
    return {};
  }
  // 2D basis on the plane
  const FVector Seed = FMath::Abs(Normal.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector;
  const FVector U = FVector::CrossProduct(Seed, Normal).GetSafeNormal();
  const FVector V = FVector::CrossProduct(Normal, U);
  TArray<FVector2D> P2;
  for (const FVector &P : Raw)
  {
    const FVector D = P - Centroid;
    P2.Add(FVector2D(FVector::DotProduct(D, U), FVector::DotProduct(D, V)));
  }
  TArray<FVector2D> Hull = OffsetConvex(ConvexHull(P2), MarginCm);
  if (Hull.Num() < 3)
  {
    return {};
  }
  TArray<FVector> Out;
  for (const FVector2D &Q : Hull)
  {
    Out.Add(Centroid + U * Q.X + V * Q.Y);
  }
  return Out;
}

double SimDriveCalibrationMath::PolygonArea(const TArray<FVector> &Polygon)
{
  FVector Sum = FVector::ZeroVector;
  for (int32 I = 0; I < Polygon.Num(); ++I)
  {
    Sum += FVector::CrossProduct(Polygon[I], Polygon[(I + 1) % Polygon.Num()]);
  }
  return Sum.Size() * 0.5;
}

bool SimDriveCalibrationMath::RigidFromPoints(const TArray<FVector> &From, const TArray<FVector> &To, FTransform &Out)
{
  if (From.Num() < 3 || From.Num() != To.Num())
  {
    return false;
  }
  FVector Ca = FVector::ZeroVector, Cb = FVector::ZeroVector;
  for (int32 I = 0; I < From.Num(); ++I)
  {
    Ca += From[I];
    Cb += To[I];
  }
  Ca /= From.Num();
  Cb /= To.Num();
  double S[3][3] = {};
  for (int32 I = 0; I < From.Num(); ++I)
  {
    const FVector A = From[I] - Ca, B = To[I] - Cb;
    const double Av[3] = {A.X, A.Y, A.Z}, Bv[3] = {B.X, B.Y, B.Z};
    for (int R = 0; R < 3; ++R)
    {
      for (int C = 0; C < 3; ++C)
      {
        S[R][C] += Av[R] * Bv[C];
      }
    }
  }
  // Horn (1987): the rotation is the eigenvector of N with the largest eigenvalue.
  const double Sxx = S[0][0], Sxy = S[0][1], Sxz = S[0][2], Syx = S[1][0], Syy = S[1][1], Syz = S[1][2],
               Szx = S[2][0], Szy = S[2][1], Szz = S[2][2];
  double N[4][4] = {
      {Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx},
      {Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz},
      {Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy},
      {Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz}};
  double Values[4], Vectors[4][4];
  JacobiEigen<4>(N, Values, Vectors);
  int Best = 0;
  for (int I = 1; I < 4; ++I)
  {
    Best = Values[I] > Values[Best] ? I : Best;
  }
  const FQuat Q(Vectors[1][Best], Vectors[2][Best], Vectors[3][Best], Vectors[0][Best]);
  if (Q.IsIdentity(1e-12) && Values[Best] < 1e-9)
  {
    return false;
  }
  const FQuat R = Q.GetNormalized();
  Out = FTransform(R, Cb - R.RotateVector(Ca));
  return true;
}

bool SimDriveCalibrationMath::TipOffset(const TArray<FTransform> &Poses, FVector &OffsetLocal, FVector &PivotWorld)
{
  if (Poses.Num() < 3)
  {
    return false;
  }
  // R_i o - p = -t_i  ->  normal equations (A^T A) x = A^T b, x = (o, p)
  double M[6][6] = {}, B[6] = {}, X[6] = {};
  for (const FTransform &T : Poses)
  {
    const FMatrix R = T.ToMatrixNoScale();
    const FVector Tr = T.GetLocation();
    // R.M[row][col] in UE is the transposed layout: column vectors are the axes -> use TransformVector
    double A[3][6];
    for (int Axis = 0; Axis < 3; ++Axis)
    {
      const FVector Col = T.TransformVectorNoScale(FVector(Axis == 0, Axis == 1, Axis == 2));
      A[0][Axis] = Col.X;
      A[1][Axis] = Col.Y;
      A[2][Axis] = Col.Z;
    }
    for (int Row = 0; Row < 3; ++Row)
    {
      for (int K = 0; K < 3; ++K)
      {
        A[Row][3 + K] = Row == K ? -1.0 : 0.0;
      }
    }
    const double Bv[3] = {-Tr.X, -Tr.Y, -Tr.Z};
    for (int I = 0; I < 6; ++I)
    {
      for (int J = 0; J < 6; ++J)
      {
        for (int Row = 0; Row < 3; ++Row)
        {
          M[I][J] += A[Row][I] * A[Row][J];
        }
      }
      for (int Row = 0; Row < 3; ++Row)
      {
        B[I] += A[Row][I] * Bv[Row];
      }
    }
    (void)R;
  }
  if (!Solve6(M, B, X))
  {
    return false;
  }
  OffsetLocal = FVector(X[0], X[1], X[2]);
  PivotWorld = FVector(X[3], X[4], X[5]);
  return true;
}

// ---------------------------------------------------------------------------------------------------
// file

namespace
{
  FString LegacyPath()
  {
    return FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SimDrive"), TEXT("cabina.json"));
  }

  FString ActiveFile()
  {
    return FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SimDrive"), TEXT("cabina_activa.txt"));
  }
} // namespace

FString FSimDriveCalibration::ProfilesDir()
{
  return FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SimDrive"), TEXT("cabinas"));
}

FString FSimDriveCalibration::ProfilePath(const FString &Name)
{
  return FPaths::Combine(ProfilesDir(), Name + TEXT(".json"));
}

TArray<FString> FSimDriveCalibration::ListProfiles()
{
  TArray<FString> Files;
  IFileManager::Get().FindFiles(Files, *FPaths::Combine(ProfilesDir(), TEXT("*.json")), true, false);
  TArray<FString> Names;
  for (const FString &File : Files)
  {
    if (!FPaths::GetBaseFilename(File).Contains(TEXT(".")))  // older copies were "<name>.<date>.json"
    {
      Names.Add(FPaths::GetBaseFilename(File));
    }
  }
  Names.Sort();
  return Names;
}

FString FSimDriveCalibration::ActiveProfile()
{
  FString Name;
  if (FFileHelper::LoadFileToString(Name, *ActiveFile()))
  {
    Name = Name.TrimStartAndEnd();
    if (!Name.IsEmpty() && FPaths::FileExists(ProfilePath(Name)))
    {
      return Name;
    }
  }
  return FString();
}

void FSimDriveCalibration::SetActiveProfile(const FString &Name)
{
  if (Name.IsEmpty())
  {
    IFileManager::Get().Delete(*ActiveFile());
    return;
  }
  FFileHelper::SaveStringToFile(Name, *ActiveFile(), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

FString FSimDriveCalibration::NextProfileName()
{
  const TArray<FString> Names = ListProfiles();
  for (int32 N = 1;; ++N)
  {
    const FString Name = FString::Printf(TEXT("Cabina %d"), N);
    if (!Names.Contains(Name))
    {
      return Name;
    }
  }
}

FString FSimDriveCalibration::DefaultPath()
{
  // the single calibration of earlier versions becomes the first configuration
  if (FPaths::FileExists(LegacyPath()) && ListProfiles().Num() == 0)
  {
    IFileManager::Get().MakeDirectory(*ProfilesDir(), true);
    const FString First = NextProfileName();
    if (IFileManager::Get().Move(*ProfilePath(First), *LegacyPath()))
    {
      SetActiveProfile(First);
    }
  }
  const FString Active = ActiveProfile();
  return Active.IsEmpty() ? LegacyPath() : ProfilePath(Active);
}

bool FSimDriveCalibration::Load(const FString &Path, FString *Error)
{
  auto Fail = [&](const FString &Message) {
    if (Error != nullptr)
    {
      *Error = Message;
    }
    return false;
  };
  FString Text;
  if (!FFileHelper::LoadFileToString(Text, *Path))
  {
    return Fail(TEXT("cannot read ") + Path);
  }
  TSharedPtr<FJsonObject> Root;
  if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
  {
    return Fail(TEXT("invalid JSON ") + Path);
  }
  *this = FSimDriveCalibration();
  Root->TryGetStringField(TEXT("space"), Space);
  ReadPoint(Root->TryGetField(TEXT("eye")), Eye);
  FVector Fwd;
  if (ReadPoint(Root->TryGetField(TEXT("forward")), Fwd) && !Fwd.IsNearlyZero())
  {
    Forward = Fwd.GetSafeNormal();
  }
  ReadShapes(Root, TEXT("windows"), Windows);
  ReadShapes(Root, TEXT("mirrors"), Mirrors);
  double MarginM = MarginCm / 100.0;
  if (Root->TryGetNumberField(TEXT("margin_m"), MarginM))
  {
    MarginCm = MarginM * 100.0;
  }
  const TArray<TSharedPtr<FJsonValue>> *MarksJson = nullptr;
  if (Root->TryGetArrayField(TEXT("marks"), MarksJson))
  {
    for (const TSharedPtr<FJsonValue> &M : *MarksJson)
    {
      FVector V;
      if (ReadPoint(M, V))
      {
        Marks.Add(V);
      }
    }
  }
  const TSharedPtr<FJsonObject> *Anchor = nullptr;
  if (Root->TryGetObjectField(TEXT("anchor"), Anchor))
  {
    (*Anchor)->TryGetStringField(TEXT("uuid"), AnchorUuid);
    const TArray<TSharedPtr<FJsonValue>> *Pose = nullptr;
    if ((*Anchor)->TryGetArrayField(TEXT("pose"), Pose) && Pose->Num() == 7)
    {
      AnchorPose = FTransform(
          FQuat((*Pose)[3]->AsNumber(), (*Pose)[4]->AsNumber(), (*Pose)[5]->AsNumber(), (*Pose)[6]->AsNumber()),
          FVector((*Pose)[0]->AsNumber(), (*Pose)[1]->AsNumber(), (*Pose)[2]->AsNumber()) * 100.0);
    }
  }
  Root->TryGetStringField(TEXT("calibrated"), Calibrated);
  if (Windows.Num() == 0)
  {
    return Fail(TEXT("no \"windows\" in ") + Path);
  }
  return true;
}

bool FSimDriveCalibration::Save(const FString &Path, bool bBackup) const
{
  IFileManager &Files = IFileManager::Get();
  Files.MakeDirectory(*FPaths::GetPath(Path), true);
  if (bBackup && Files.FileExists(*Path))
  {
    const FString Stamp = FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S"));
    // copies in a subfolder, so they are not listed as configurations
    const FString Copies = FPaths::Combine(FPaths::GetPath(Path), TEXT("copias"));
    Files.MakeDirectory(*Copies, true);
    Files.Copy(*FPaths::Combine(Copies, FPaths::GetBaseFilename(Path) + TEXT(".") + Stamp + TEXT(".json")), *Path);
  }
  TSharedPtr<FJsonObject> Root = MakeShared<FJsonObject>();
  Root->SetNumberField(TEXT("version"), 1);
  Root->SetStringField(TEXT("space"), Space);
  Root->SetStringField(TEXT("units"), TEXT("m"));
  Root->SetArrayField(TEXT("eye"), PointJson(Eye));
  Root->SetArrayField(TEXT("forward"), PointJson(Forward * 100.0));  // unit vector (stored as metres x 1)
  Root->SetObjectField(TEXT("windows"), ShapesJson(Windows));
  if (Mirrors.Num() > 0)
  {
    Root->SetObjectField(TEXT("mirrors"), ShapesJson(Mirrors));
  }
  Root->SetNumberField(TEXT("margin_m"), MarginCm / 100.0);
  if (Marks.Num() > 0)
  {
    TArray<TSharedPtr<FJsonValue>> MarksJson;
    for (const FVector &M : Marks)
    {
      MarksJson.Add(MakeShared<FJsonValueArray>(PointJson(M)));
    }
    Root->SetArrayField(TEXT("marks"), MarksJson);
  }
  if (!AnchorUuid.IsEmpty())
  {
    TSharedPtr<FJsonObject> Anchor = MakeShared<FJsonObject>();
    Anchor->SetStringField(TEXT("uuid"), AnchorUuid);
    const FVector L = AnchorPose.GetLocation() / 100.0;
    const FQuat Q = AnchorPose.GetRotation();
    Anchor->SetArrayField(TEXT("pose"), {MakeShared<FJsonValueNumber>(L.X), MakeShared<FJsonValueNumber>(L.Y),
        MakeShared<FJsonValueNumber>(L.Z), MakeShared<FJsonValueNumber>(Q.X), MakeShared<FJsonValueNumber>(Q.Y),
        MakeShared<FJsonValueNumber>(Q.Z), MakeShared<FJsonValueNumber>(Q.W)});
    Root->SetObjectField(TEXT("anchor"), Anchor);
  }
  Root->SetStringField(TEXT("calibrated"), Calibrated.IsEmpty() ? FDateTime::Now().ToIso8601() : Calibrated);
  FString Text;
  const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Text);
  if (!FJsonSerializer::Serialize(Root.ToSharedRef(), Writer))
  {
    return false;
  }
  return FFileHelper::SaveStringToFile(Text, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

FTransform FSimDriveCalibration::TrackingToVehicle(const FVector &SeatCm) const
{
  if (!IsStage())
  {
    return FTransform(SeatCm);
  }
  FVector Flat(Forward.X, Forward.Y, 0.0);
  if (!Flat.Normalize())
  {
    Flat = FVector::ForwardVector;
  }
  // rotate the tracking frame so that Flat becomes +X, then put the eye on the seat
  const FQuat Yaw(FVector::UpVector, -FMath::Atan2(Flat.Y, Flat.X));
  return FTransform(Yaw, SeatCm - Yaw.RotateVector(Eye));
}

void FSimDriveCalibration::Transform(const FTransform &T)
{
  Eye = T.TransformPosition(Eye);
  Forward = T.TransformVectorNoScale(Forward).GetSafeNormal();
  for (FSimDriveShape &S : Windows)
  {
    for (FVector &P : S.Points)
    {
      P = T.TransformPosition(P);
    }
  }
  for (FSimDriveShape &S : Mirrors)
  {
    for (FVector &P : S.Points)
    {
      P = T.TransformPosition(P);
    }
  }
  for (FVector &M : Marks)
  {
    M = T.TransformPosition(M);
  }
  if (!AnchorUuid.IsEmpty())
  {
    AnchorPose = AnchorPose * T;  // the anchor is part of the cabin: it moves with it
  }
}

bool FSimDriveCalibration::RealignWithMarks(const TArray<FVector> &TouchedNow, double MaxErrorCm, double &OutErrorCm,
    FString *OutWhy, double MaxTiltDeg)
{
  auto Why = [OutWhy](const FString &Text) { if (OutWhy != nullptr) { *OutWhy = Text; } };
  OutErrorCm = -1.0;
  if (Marks.Num() != 3 || TouchedNow.Num() != 3)
  {
    Why(TEXT("no three saved marks"));
    return false;
  }
  FTransform T;
  if (!SimDriveCalibrationMath::RigidFromPoints(Marks, TouchedNow, T))
  {
    Why(TEXT("the touched marks are in a line"));
    return false;
  }
  OutErrorCm = 0.0;
  for (int32 I = 0; I < 3; ++I)
  {
    OutErrorCm = FMath::Max(OutErrorCm, FVector::Dist(T.TransformPosition(Marks[I]), TouchedNow[I]));
  }
  const double TiltDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(
      FVector::DotProduct(T.TransformVectorNoScale(FVector::UpVector), FVector::UpVector), -1.0, 1.0)));
  if (TiltDeg > MaxTiltDeg)
  {
    Why(FString::Printf(TEXT("the fit tilts the cabin %.0f deg: wrong order"), TiltDeg));
    return false;
  }
  if (OutErrorCm > MaxErrorCm)
  {
    Why(FString::Printf(TEXT("%.1f cm off: wrong order or a mark moved"), OutErrorCm));
    return false;
  }
  Transform(T);
  return true;
}

FString FSimDriveCalibration::CheckMarks(const TArray<FVector> &M)
{
  if (M.Num() != 3)
  {
    return TEXT("hacen falta 3 marcas");
  }
  const double D[3] = {FVector::Dist(M[0], M[1]), FVector::Dist(M[1], M[2]), FVector::Dist(M[2], M[0])};
  const double Shortest = FMath::Min3(D[0], D[1], D[2]);
  if (Shortest < 20.0)
  {
    return FString::Printf(TEXT("dos marcas a %.0f cm: sepáralas al menos 20 cm"), Shortest);
  }
  // sides of similar length: touching them in another order could still fit
  const double Gap = FMath::Min3(FMath::Abs(D[0] - D[1]), FMath::Abs(D[1] - D[2]), FMath::Abs(D[2] - D[0]));
  if (Gap < 8.0)
  {
    return FString::Printf(TEXT("triángulo casi simétrico (lados de %.0f, %.0f y %.0f cm): mueve una marca para que los tres lados sean distintos"),
        D[0], D[1], D[2]);
  }
  return FString();
}

// ---------------------------------------------------------------------------------------------------
// self-test: simdrive.Calib.SelfTest

namespace
{
  void RunSelfTest()
  {
    using namespace SimDriveCalibrationMath;
    FRandomStream Rng(42);
    int32 Failed = 0;
    auto Check = [&](bool bOk, const FString &What) {
      UE_LOG(LogCarla, Log, TEXT("SimDrive calib self-test: %s %s"), bOk ? TEXT("PASS") : TEXT("FAIL"), *What);
      Failed += bOk ? 0 : 1;
    };
    // A windscreen-like quad (cm, vehicle frame) and a "real cockpit" somewhere in tracking space.
    const TArray<FVector> Truth = {{60, -70, 120}, {60, 70, 120}, {95, 75, 85}, {95, -75, 85}};
    const FTransform Hidden(FQuat(FVector(0.1, 0.2, 1).GetSafeNormal(), 0.7), FVector(137, -42, 18));
    // touched points: corners + points along the edges, all with up to 3 mm noise
    TArray<FVector> Touched;
    for (int32 I = 0; I < 4; ++I)
    {
      for (double F : {0.0, 0.35, 0.7})
      {
        const FVector P = FMath::Lerp(Truth[I], Truth[(I + 1) % 4], F);
        Touched.Add(Hidden.TransformPosition(P) + FVector(Rng.FRandRange(-0.3, 0.3), Rng.FRandRange(-0.3, 0.3), Rng.FRandRange(-0.3, 0.3)));
      }
    }
    TArray<FVector> TruthT;
    for (const FVector &P : Truth)
    {
      TruthT.Add(Hidden.TransformPosition(P));
    }
    const TArray<FVector> Clean = CleanOpening(Touched, 0.0);
    const double Ratio = Clean.Num() >= 3 ? PolygonArea(Clean) / PolygonArea(TruthT) : 0.0;
    Check(FMath::Abs(Ratio - 1.0) < 0.02, FString::Printf(TEXT("opening from 12 noisy points: %d vertices, area ratio %.4f"), Clean.Num(), Ratio));
    const TArray<FVector> Grown = CleanOpening(Touched, 1.5);
    const double Growth = PolygonArea(Grown) - PolygonArea(Clean);
    const double Perimeter = 2 * ((Truth[1] - Truth[0]).Size() + (Truth[2] - Truth[1]).Size());
    Check(FMath::Abs(Growth / (1.5 * Perimeter) - 1.0) < 0.1, FString::Printf(TEXT("margin 1.5 cm grows area by %.0f cm2 (~%.0f expected)"), Growth, 1.5 * Perimeter));
    // re-alignment from 3 marks after the tracking origin moved
    const TArray<FVector> Marks = {{20, -40, 90}, {25, 40, 92}, {-10, 0, 70}};
    const FTransform Moved(FQuat(FVector::UpVector, 1.2) * FQuat(FVector::ForwardVector, 0.03), FVector(-300, 55, 4));
    TArray<FVector> MarksNow;
    for (const FVector &M : Marks)
    {
      MarksNow.Add(Moved.TransformPosition(M) + FVector(Rng.FRandRange(-0.2, 0.2), Rng.FRandRange(-0.2, 0.2), Rng.FRandRange(-0.2, 0.2)));
    }
    FTransform Recovered;
    const bool bRigid = RigidFromPoints(Marks, MarksNow, Recovered);
    double MaxErr = 0.0;
    for (const FVector &P : Truth)
    {
      MaxErr = FMath::Max(MaxErr, (Recovered.TransformPosition(P) - Moved.TransformPosition(P)).Size());
    }
    Check(bRigid && MaxErr < 1.0, FString::Printf(TEXT("re-alignment from 3 marks: max error %.2f cm on the windscreen"), MaxErr));
    // tracking -> vehicle: the eye lands on the seat, forward on +X
    FSimDriveCalibration Cal;
    Cal.Space = TEXT("stage");
    Cal.Eye = FVector(10, 20, 115);
    Cal.Forward = FVector(0, 1, 0.05).GetSafeNormal();
    const FVector Seat(-32, -37, 114);
    const FTransform T = Cal.TrackingToVehicle(Seat);
    const FVector EyeV = T.TransformPosition(Cal.Eye);
    const FVector FwdV = T.TransformVectorNoScale(FVector(0, 1, 0));
    Check((EyeV - Seat).Size() < 0.01 && FwdV.X > 0.999, FString::Printf(TEXT("tracking->vehicle: eye at %s, forward %s"), *EyeV.ToString(), *FwdV.ToString()));
    // controller tip offset (pivot calibration)
    const FVector TipLocal(12, 0, -2), Pivot(40, 10, 80);
    TArray<FTransform> Poses;
    for (int32 I = 0; I < 6; ++I)
    {
      const FQuat R(FVector(Rng.FRandRange(-1, 1), Rng.FRandRange(-1, 1), Rng.FRandRange(-1, 1)).GetSafeNormal(), Rng.FRandRange(0.3, 1.2));
      Poses.Add(FTransform(R, Pivot - R.RotateVector(TipLocal)));
    }
    FVector Off, Piv;
    const bool bTip = TipOffset(Poses, Off, Piv);
    Check(bTip && (Off - TipLocal).Size() < 0.01 && (Piv - Pivot).Size() < 0.01, FString::Printf(TEXT("controller tip offset %s (true %s)"), *Off.ToString(), *TipLocal.ToString()));
    // file round trip
    Cal.Windows = {{TEXT("delantera"), Clean}};
    Cal.Marks = Marks;
    Cal.AnchorUuid = TEXT("test-uuid");
    Cal.AnchorPose = FTransform(FQuat(FVector::UpVector, 0.5), FVector(1, 2, 3));
    const FString Path = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SimDrive"), TEXT("selftest.json"));
    FSimDriveCalibration Back;
    const bool bIo = Cal.Save(Path, false) && Back.Load(Path);
    const bool bSame = bIo && Back.IsStage() && Back.Windows.Num() == 1 && Back.Windows[0].Points.Num() == Clean.Num()
        && (Back.Windows[0].Points[0] - Clean[0]).Size() < 0.01 && Back.Marks.Num() == 3 && Back.AnchorUuid == Cal.AnchorUuid
        && (Back.Eye - Cal.Eye).Size() < 0.01 && (Back.Forward - Cal.Forward).Size() < 1e-4
        && (Back.AnchorPose.GetLocation() - Cal.AnchorPose.GetLocation()).Size() < 0.01;
    Check(bSame, TEXT("cabina.json save/load round trip"));
    IFileManager::Get().Delete(*Path);
    // the whole calibration re-aligned with the marks touched again: windows, eye and anchor follow
    // (the windscreen in the cabin's own frame, within a metre of the marks as in a real cockpit)
    {
      FSimDriveCalibration R = Cal;
      R.Windows = {{TEXT("delantera"), Truth}};
      double Err = 0.0;
      const bool bOk = R.RealignWithMarks(MarksNow, 3.0, Err);
      double WinErr = 0.0;
      for (int32 I = 0; I < Truth.Num(); ++I)
      {
        WinErr = FMath::Max(WinErr, FVector::Dist(R.Windows[0].Points[I], Moved.TransformPosition(Truth[I])));
      }
      const double EyeErr = FVector::Dist(R.Eye, Moved.TransformPosition(Cal.Eye));
      const double AnchorErr = FVector::Dist(R.AnchorPose.GetLocation(), Moved.TransformPosition(Cal.AnchorPose.GetLocation()));
      Check(bOk && Err < 1.0 && WinErr < 1.0 && EyeErr < 1.0 && AnchorErr < 1.0, FString::Printf(
          TEXT("realign with marks: residual %.2f cm, window %.2f, eye %.2f, anchor %.2f cm"), Err, WinErr, EyeErr, AnchorErr));
      // marks touched in the wrong order, with the production limit (3 cm): every swap refused
      for (const TArray<int32> &Order : TArray<TArray<int32>>{{1, 0, 2}, {0, 2, 1}, {2, 1, 0}, {1, 2, 0}, {2, 0, 1}})
      {
        FSimDriveCalibration W = Cal;
        const TArray<FVector> Swapped = {MarksNow[Order[0]], MarksNow[Order[1]], MarksNow[Order[2]]};
        FString Why;
        const bool bRefused = !W.RealignWithMarks(Swapped, 3.0, Err, &Why) && (W.Eye - Cal.Eye).IsNearlyZero();
        Check(bRefused, FString::Printf(TEXT("realign refuses marks in order %d%d%d (%s)"), Order[0], Order[1], Order[2], *Why));
      }
      Check(!FSimDriveCalibration::CheckMarks(Marks).IsEmpty(), FString::Printf(TEXT("near-symmetric test marks are flagged: %s"),
          *FSimDriveCalibration::CheckMarks(Marks)));
      Check(FSimDriveCalibration::CheckMarks({{20, -40, 90}, {25, 45, 92}, {0, -10, 50}}).IsEmpty(), TEXT("well spread marks pass the check"));
    }
    // anchor displacement: a point fixed to the anchor follows it
    {
      const FTransform Saved(FQuat(FVector::UpVector, 0.4), FVector(30, -10, 100));
      // tracking spaces are gravity-aligned: the origin can only turn about the vertical and shift
      const FTransform Level(FQuat(FVector::UpVector, 1.2), FVector(-300, 55, 4));
      const FTransform Now = Saved * Level;
      const FTransform D = SimDriveAnchor::Displacement(Saved, Now);
      const double E = FVector::Dist(D.TransformPosition(Truth[2]), Level.TransformPosition(Truth[2]));
      Check(E < 0.01, FString::Printf(TEXT("anchor displacement maps the cabin: error %.4f cm"), E));
      // a reading of the anchor tilted by 1 deg (orientation noise) leaves the cabin level
      const FTransform Noisy(FQuat(FVector::ForwardVector, FMath::DegreesToRadians(1.0)) * Now.GetRotation(), Now.GetLocation());
      const FTransform DN = SimDriveAnchor::Displacement(Saved, Noisy);
      const double Tilt = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(DN.GetRotation().GetUpVector().Z, -1.0, 1.0)));
      const double EN = FVector::Dist(DN.TransformPosition(Truth[2]), Level.TransformPosition(Truth[2]));
      Check(Tilt < 0.001 && EN < 1.0, FString::Printf(TEXT("anchor tilt noise ignored: tilt %.4f deg, error %.3f cm"), Tilt, EN));
    }
    UE_LOG(LogCarla, Log, TEXT("SimDrive calib self-test: %s"), Failed == 0 ? TEXT("ALL PASSED") : *FString::Printf(TEXT("%d FAILED"), Failed));
  }

  FAutoConsoleCommand SelfTestCommand(
      TEXT("simdrive.Calib.SelfTest"),
      TEXT("Runs the SimDrive cockpit-calibration maths checks (results in the log)."),
      FConsoleCommandDelegate::CreateStatic(&RunSelfTest));
} // namespace
