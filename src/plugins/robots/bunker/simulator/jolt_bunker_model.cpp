/**
 * @file <argos3/plugins/robots/bunker/simulator/jolt_bunker_model.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "jolt_bunker_model.h"
#include "bunker_entity.h"

#include <argos3/plugins/simulator/entities/wheeled_entity.h>
#include <argos3/plugins/simulator/physics_engines/jolt/jolt_shape_manager.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

namespace argos {

   /****************************************/
   /****************************************/

   /* AgileX BUNKER datasheet: 1023 x 778 x 400 mm, 150 kg, 90 mm minimum
    * ground clearance, climbs 170 mm; tracks round 0.1 m sprockets. */
   const Real CJoltBunkerModel::BUNKER_LENGTH       = 1.023f;
   const Real CJoltBunkerModel::BUNKER_WIDTH        = 0.778f;
   const Real CJoltBunkerModel::BUNKER_HEIGHT       = 0.380f;
   const Real CJoltBunkerModel::BUNKER_MASS         = 150.0f;
   const Real CJoltBunkerModel::BUNKER_TRACK_GAUGE  = 0.620f;
   const Real CJoltBunkerModel::BUNKER_CLEARANCE    = 0.090f;

   namespace {
      /* Side profile of a track, in the ground frame (x forward, z up): a
       * bottom run between rollers at x = +-0.25 and sprockets at the ends,
       * raised so that the belt forms a 29-degree approach ramp at each end
       * (AgileX BUNKER: rounded track ends, climbs 170 mm). Radius 0.1 m. */
      constexpr float RADIUS = 0.10f, ROLLER_X = 0.25f, SPROCKET_Z = 0.19f, DECK_Z = 0.29f;

      void AddProfile(JPH::Array<JPH::Vec3>& c_points, float f_end_x, float f_ground,
                      float f_y0, float f_y1, float f_bottom) {
         for(float fY : {f_y0, f_y1}) {
            for(int i = 0; i < 16; ++i) {
               const float fA = 2.0f * JPH::JPH_PI * float(i) / 16.0f;
               const float fC = std::cos(fA) * RADIUS, fS = std::sin(fA) * RADIUS;
               for(float fSide : {-1.0f, 1.0f}) {
                  c_points.push_back(JPH::Vec3(fSide * ROLLER_X + fC, fY,
                                               f_ground + std::max(f_bottom, RADIUS + fS)));
                  c_points.push_back(JPH::Vec3(fSide * f_end_x + fC, fY,
                                               f_ground + std::max(f_bottom, SPROCKET_Z + fS)));
               }
            }
         }
      }
   }

   /****************************************/
   /****************************************/

   CJoltBunkerModel::CJoltBunkerModel(CJoltEngine& c_engine,
                                              CBunkerEntity& c_entity) :
      CJoltGroundRobotModel(c_engine, c_entity),
      m_cBunkerEntity(c_entity),
      m_cWheeledEntity(c_entity.GetWheeledEntity()) {
      /* Register auxiliary anchors */
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("body"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("left_tracks"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("right_tracks"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("lidar"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("camera"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);
      RegisterAnchorMethod<CJoltBunkerModel>(
         GetEmbodiedEntity().GetAnchor("imu"),
         &CJoltBunkerModel::UpdateAuxiliaryAnchor);

      /* The body is a box standing on the origin anchor */
      JPH::Vec3 cAnchorOffset(0.0f, 0.0f, float(BUNKER_HEIGHT) * 0.5f);
      SAnchor& sAnchor = GetEmbodiedEntity().GetOriginAnchor();
      JPH::Quat cRotation = ToJolt(sAnchor.Orientation);
      JPH::RVec3 cPosition = ToJolt(sAnchor.Position) + cRotation * cAnchorOffset;
      /* Two tracks (capsules round the sprocket axles, so their ends are
       * rounded like the real belts), a belly between them at the real 90 mm
       * ground clearance and the deck above the tracks; the centre of mass
       * stays where the old box had it. */
      const float fGround = -float(BUNKER_HEIGHT) * 0.5f;
      const float fEndX = float(BUNKER_LENGTH) * 0.5f - RADIUS;
      const float fTrackY = float(BUNKER_WIDTH) * 0.5f - RADIUS;
      JPH::StaticCompoundShapeSettings cCompound;
      for(float fSide : {-1.0f, 1.0f}) {
         JPH::Array<JPH::Vec3> cTrack;
         AddProfile(cTrack, fEndX, fGround, fSide * (fTrackY - RADIUS), fSide * (fTrackY + RADIUS), 0.0f);
         cCompound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                            new JPH::ConvexHullShapeSettings(cTrack, 0.01f));
      }
      JPH::Array<JPH::Vec3> cBelly;
      AddProfile(cBelly, fEndX, fGround, -(fTrackY - RADIUS), fTrackY - RADIUS, float(BUNKER_CLEARANCE));
      cCompound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                         new JPH::ConvexHullShapeSettings(cBelly, 0.01f));
      const float fTop = -fGround, fDeck = fGround + DECK_Z;
      cCompound.AddShape(JPH::Vec3(0.0f, 0.0f, 0.5f * (fDeck + fTop)), JPH::Quat::sIdentity(),
                         new JPH::BoxShape(JPH::Vec3(float(BUNKER_LENGTH) * 0.5f,
                                                     float(BUNKER_WIDTH) * 0.5f,
                                                     0.5f * (fTop - fDeck)), 0.01f));
      JPH::ShapeSettings::ShapeResult cBodyResult = cCompound.Create();
      if(cBodyResult.HasError())
         THROW_ARGOSEXCEPTION("Bunker body shape: " << cBodyResult.GetError().c_str());
      JPH::ShapeRefC cBody = cBodyResult.Get();
      JPH::ShapeSettings::ShapeResult cShapeResult =
         JPH::OffsetCenterOfMassShapeSettings(-cBody->GetCenterOfMass(), cBody).Create();
      if(cShapeResult.HasError())
         THROW_ARGOSEXCEPTION("Bunker body shape: " << cShapeResult.GetError().c_str());
      JPH::ShapeRefC cShape = cShapeResult.Get();
      JPH::BodyCreationSettings cSettings(
         cShape,
         cPosition, cRotation,
         JPH::EMotionType::Dynamic,
         JoltLayers::MOVING);
      cSettings.mFriction = c_engine.GetDefaultFriction();
      cSettings.mEnhancedInternalEdgeRemoval = true;
      cSettings.mLinearDamping = 0.0f;
      cSettings.mAngularDamping = 0.0f;
      /* Differential/skid drive: translate in world X/Y/Z while retaining
       * contact-driven roll and pitch. */
      cSettings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX |
                               JPH::EAllowedDOFs::TranslationY |
                               JPH::EAllowedDOFs::TranslationZ |
                               JPH::EAllowedDOFs::RotationX |
                               JPH::EAllowedDOFs::RotationY |
                               JPH::EAllowedDOFs::RotationZ;
      cSettings.mMotionQuality = JPH::EMotionQuality::LinearCast;
      cSettings.mAllowSleeping = false;
      cSettings.mOverrideMassProperties =
         JPH::EOverrideMassProperties::CalculateInertia;
      cSettings.mMassPropertiesOverride.mMass = float(BUNKER_MASS);
      CreateBody(cSettings, &sAnchor, cAnchorOffset, JPH::Quat::sIdentity());
      UpdateEntityStatus();
   }

   /****************************************/
   /****************************************/

   void CJoltBunkerModel::UpdateFromEntityStatus() {
      const Real* pfWheelVelocities = m_cWheeledEntity.GetWheelVelocities();
      Real fLinear = (pfWheelVelocities[0] + pfWheelVelocities[1]) * 0.5f;
      Real fAngular = (pfWheelVelocities[1] - pfWheelVelocities[0]) / BUNKER_TRACK_GAUGE;

      SetDriveVelocity(fLinear, fAngular);
   }

   /****************************************/
   /****************************************/

   CJoltModel::SContactSurfaceVelocity CJoltBunkerModel::GetContactSurfaceVelocity(
      const JPH::Body& c_body,
      JPH::Vec3Arg c_support_normal,
      JPH::RVec3Arg c_contact_offset,
      const JPH::ContactPoints& c_contact_points) const {
      if(c_contact_points.empty()) return {};
      const JPH::Quat cRotation = c_body.GetRotation();
      const JPH::Quat cInverse = cRotation.Conjugated();
      /* Jolt may merge the manifolds of both tracks (similar normals): drive
       * only when every point lies on a track, within its width and below the
       * deck; a chassis contact stays passive. */
      const float fGround = -float(BUNKER_HEIGHT) * 0.5f;
      const float fInner = float(BUNKER_WIDTH) * 0.5f - 2.0f * RADIUS - 0.01f;
      for(const JPH::Vec3& cPoint : c_contact_points) {
         const JPH::Vec3 cLocal = cInverse * JPH::Vec3(
            c_contact_offset + cPoint - c_body.GetCenterOfMassPosition());
         if(std::abs(cLocal.GetY()) < fInner || cLocal.GetZ() > fGround + DECK_Z - 0.01f) return {};
      }
      /* The belt runs round the track: at a contact whose outward normal is n
       * (in the side plane) it moves along y x n, backwards on the bottom
       * run, down the front ramp, up the rear one. */
      JPH::Vec3 cOut = cInverse * -c_support_normal;
      cOut.SetY(0.0f);
      if(cOut.LengthSq() < 0.25f) return {};
      cOut = cOut.Normalized();
      const JPH::Vec3 cBelt(cOut.GetZ(), 0.0f, -cOut.GetX());
      auto sVelocity = CJoltGroundRobotModel::GetContactSurfaceVelocity(
         c_body, cRotation * JPH::Vec3::sAxisZ(), c_contact_offset, c_contact_points);
      sVelocity.Linear = cRotation * (cBelt * DriveLinearVelocity());
      return sVelocity;
   }

   /****************************************/
   /****************************************/

   void CJoltBunkerModel::UpdateAuxiliaryAnchor(SAnchor& s_anchor) {
      s_anchor.Position = s_anchor.OffsetPosition;
      s_anchor.Position.Rotate(GetEmbodiedEntity().GetOriginAnchor().Orientation);
      s_anchor.Position += GetEmbodiedEntity().GetOriginAnchor().Position;
      s_anchor.Orientation = GetEmbodiedEntity().GetOriginAnchor().Orientation * s_anchor.OffsetOrientation;
   }

   /****************************************/
   /****************************************/

   REGISTER_STANDARD_JOLT_OPERATIONS_ON_ENTITY(CBunkerEntity, CJoltBunkerModel);

}

