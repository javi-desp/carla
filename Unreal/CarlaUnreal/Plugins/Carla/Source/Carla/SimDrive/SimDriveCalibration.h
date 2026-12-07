// SimDrive (Robix Technologies): calibration of the real cockpit from inside the headset.
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.
//
// The window openings (and mirrors) of the real cabin are measured with the controller in the
// headset's tracking space ("stage"). Hung from the same origin as the HMD camera they match the real
// glass by construction; two extra measurements place the virtual city: the reference eye (driver
// sitting normally), which goes to the virtual car's seat, and "forward", which goes to its +X axis.
// Saved to Saved/SimDrive/cabina.json (metres) and re-aligned on start-up with a Meta spatial anchor
// or three fixed marks (see SimDrive docs/CALIBRACION_VR.md).

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include <util/ue-header-guard-end.h>

/// A named polygon (window opening or mirror), points in centimetres.
struct FSimDriveShape
{
  FString Name;
  TArray<FVector> Points;
};

/// Contents of a cabin file. Internally everything is in centimetres; the file is in metres.
struct CARLA_API FSimDriveCalibration
{
  /// "vehicle": CARLA vehicle frame (cabins measured on a virtual car, e.g. model3.json).
  /// "stage": headset tracking space (real cockpit calibrated in the headset).
  FString Space = TEXT("vehicle");
  FVector Eye = FVector::ZeroVector;
  FVector Forward = FVector::ForwardVector;
  TArray<FSimDriveShape> Windows;
  TArray<FSimDriveShape> Mirrors;
  /// Every opening grows by this much so no passthrough line shows on the glass's rubber seal.
  double MarginCm = 1.5;
  /// Three fixed marks in the cabin, touched at calibration time, to re-align after a tracking reset.
  TArray<FVector> Marks;
  FString AnchorUuid;
  FTransform AnchorPose = FTransform::Identity;
  FString Calibrated;

  bool IsStage() const { return Space == TEXT("stage"); }

  bool Load(const FString &Path, FString *Error = nullptr);
  /// Writes the file; with bBackup an existing file is first copied to <name>.<timestamp>.json.
  bool Save(const FString &Path, bool bBackup = true) const;

  /// Where the tracking origin goes in the vehicle frame so that the reference eye lands on SeatCm
  /// and "forward" (projected on the horizontal) on the vehicle's +X axis.
  FTransform TrackingToVehicle(const FVector &SeatCm) const;

  /// Moves every point (eye, forward, openings, mirrors, marks and the anchor pose) by T: re-alignment
  /// after the tracking origin changed (anchor or marks).
  void Transform(const FTransform &T);

  /// Re-alignment with the three fixed marks touched again now (same order as at calibration): fits
  /// the rigid transform from the saved marks to these and applies it. OutErrorCm is the largest
  /// distance left between a saved mark and the touched one. False (nothing changed, OutWhy says why)
  /// without three saved marks, with degenerate points, if the error is over MaxErrorCm (a mark that
  /// moved) or if the fit tilts the cabin more than MaxTiltDeg: the headset's tracking space only turns
  /// about the vertical, and marks touched in the wrong order fit with a flip (a nearly symmetric
  /// triangle can leave only ~2 cm of error).
  bool RealignWithMarks(const TArray<FVector> &TouchedNow, double MaxErrorCm, double &OutErrorCm,
      FString *OutWhy = nullptr, double MaxTiltDeg = 10.0);

  /// Empty if the three marks are usable for re-alignment; otherwise what is wrong with them (too
  /// close together, or so symmetric that a wrong order could fit).
  static FString CheckMarks(const TArray<FVector> &Marks);

  /// The calibration in use: Saved/SimDrive/cabinas/<configuration in use>.json. Without one in use,
  /// the old single file Saved/SimDrive/cabina.json (which the first call moves into cabinas/ as
  /// "Cabina 1" and puts in use).
  static FString DefaultPath();

  /// Saved configurations (one calibrated cockpit each) in Saved/SimDrive/cabinas/, by name.
  static FString ProfilesDir();
  static FString ProfilePath(const FString &Name);
  static TArray<FString> ListProfiles();
  /// The one in use (Saved/SimDrive/cabina_activa.txt); empty: none.
  static FString ActiveProfile();
  static void SetActiveProfile(const FString &Name);
  /// "Cabina N" with the first free N.
  static FString NextProfileName();
};

namespace SimDriveCalibrationMath
{
  /// Least-squares plane: centroid and unit normal (smallest principal axis). False with < 3 points
  /// or collinear points.
  CARLA_API bool FitPlane(const TArray<FVector> &Points, FVector &Centroid, FVector &Normal);

  /// From loose points touched around a window (any order, with noise): plane fit, projection,
  /// convex outline and outward offset by MarginCm. Returns the polygon (empty if invalid).
  CARLA_API TArray<FVector> CleanOpening(const TArray<FVector> &Raw, double MarginCm);

  /// Rigid transform (rotation + translation, no scale) that best maps From onto To (same order,
  /// >= 3 non-collinear points): Horn's quaternion method. False if degenerate.
  CARLA_API bool RigidFromPoints(const TArray<FVector> &From, const TArray<FVector> &To, FTransform &Out);

  /// Controller tip offset (in the controller's local frame) from several controller poses that all
  /// touch the same point (pivot calibration, least squares). Also returns that point.
  CARLA_API bool TipOffset(const TArray<FTransform> &Poses, FVector &OffsetLocal, FVector &PivotWorld);

  /// Area of a planar polygon (cm2).
  CARLA_API double PolygonArea(const TArray<FVector> &Polygon);
}
