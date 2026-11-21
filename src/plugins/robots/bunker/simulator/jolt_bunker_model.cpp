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
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include "jolt_bunker_drive.h"

#include <cmath>

namespace argos {

   /****************************************/
   /****************************************/

   /* AgileX BUNKER datasheet (Trossen docs, specifications): 1023 x 778 x
    * 400 mm, 150 kg, 90 mm minimum ground clearance, climbs 170 mm obstacles
    * and 36 deg slopes, two 650 W motors, 1.5 m/s. */
   const Real CJoltBunkerModel::BUNKER_LENGTH       = 1.023f;
   const Real CJoltBunkerModel::BUNKER_WIDTH        = 0.778f;
   const Real CJoltBunkerModel::BUNKER_HEIGHT       = 0.380f;
   const Real CJoltBunkerModel::BUNKER_MASS         = 150.0f;
   const Real CJoltBunkerModel::BUNKER_TRACK_GAUGE  = 0.620f;
   const Real CJoltBunkerModel::BUNKER_CLEARANCE    = 0.090f;

   namespace {

      /* Side view of a track, ground frame (x forward, z up, ground at 0),
       * read off the AgileX BUNKER "major dimensions" drawing (side view,
       * scaled by its 383 mm height mark, +-1 cm): the raised front idler,
       * three sprung road wheels, the rear sprocket. Outer radii include the
       * track. */
      struct SWheel { float X, Z, R; };
      const SWheel FRONT_IDLER   = { 0.404f, 0.218f, 0.090f};
      const SWheel ROAD_WHEELS[] = {{0.261f, 0.068f, 0.068f},
                                    {-0.027f, 0.068f, 0.068f},
                                    {-0.237f, 0.068f, 0.068f}};
      const SWheel REAR_SPROCKET = {-0.393f, 0.140f, 0.100f};
      /* Chassis: 833 mm long (drawing), top at 383 mm (drawing). */
      const float CHASSIS_LENGTH = 0.833f;
      const float CHASSIS_TOP    = 0.383f;
      /* Chassis belly flat at the clearance over its middle, then chamfered
       * at 45 deg to the slanted chassis ends (drawing). */
      const float BELLY_FLAT     = 0.25f;
      /* Deck over the tracks, above the front idler (0.308). */
      const float DECK_BOTTOM    = 0.320f;
      /* The rigid track hull stands this far above the road wheels' rest
       * contact: the sprung road wheels carry the load; the hull takes over
       * at the end of their travel. */
      const float HULL_INSET     = 0.030f;
      /* The belt runs between the outer road wheels and the idler/sprocket
       * bear on edges through small sprung contacts along the run's outward
       * normal (estimates: radius 3 cm, travel 6 cm, same spring). */
      const float RUN_RADIUS     = 0.030f;
      const float RUN_TRAVEL     = 0.060f;
      /* Suspension travel of the road wheels and their spring (estimates: no
       * datasheet values; 3 Hz, 0.7 of critical damping). */
      const float SUSPENSION_TRAVEL = 0.080f;
      const float SUSPENSION_HZ     = 3.0f;
      const float SUSPENSION_DAMPING = 0.7f;
      /* How far above their place the idler and sprocket can be pushed. */
      const float END_WHEEL_REACH = 0.12f;
      /* Centre of mass height (estimate: chassis 60 % of the mass centred at
       * 0.24 m, tracks and wheels 40 % at 0.10 m). */
      const float COM_HEIGHT     = 0.184f;
      void AddCircle(JPH::Array<JPH::Vec3>& c_points, const SWheel& s_wheel,
                     float f_ground, float f_y, float f_floor) {
         for(int i = 0; i < 24; ++i) {
            const float fA = 2.0f * JPH::JPH_PI * float(i) / 24.0f;
            c_points.push_back(JPH::Vec3(s_wheel.X + std::cos(fA) * s_wheel.R, f_y,
                                         f_ground + std::max(f_floor, s_wheel.Z + std::sin(fA) * s_wheel.R)));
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

      /* The body frame is BUNKER_HEIGHT/2 above the origin anchor (ground). */
      JPH::Vec3 cAnchorOffset(0.0f, 0.0f, float(BUNKER_HEIGHT) * 0.5f);
      SAnchor& sAnchor = GetEmbodiedEntity().GetOriginAnchor();
      JPH::Quat cRotation = ToJolt(sAnchor.Orientation);
      JPH::RVec3 cPosition = ToJolt(sAnchor.Position) + cRotation * cAnchorOffset;
      const float fGround = -float(BUNKER_HEIGHT) * 0.5f;
      const float fTrackW = float(BUNKER_WIDTH - BUNKER_TRACK_GAUGE);
      const float fTrackY = 0.5f * float(BUNKER_TRACK_GAUGE);
      const float fInner = fTrackY - 0.5f * fTrackW;
      JPH::StaticCompoundShapeSettings cCompound;
      /* Two rigid track hulls: the convex hull of the wheels (rounded ends),
       * inset by HULL_INSET: the sprung wheels and belt runs (below) carry the
       * outline and meet the ground and edges first. */
      for(float fSide : {-1.0f, 1.0f}) {
         JPH::Array<JPH::Vec3> cTrack;
         for(float fY : {fSide * fInner, fSide * (fInner + fTrackW)}) {
            const float fInset = HULL_INSET;
            AddCircle(cTrack, {FRONT_IDLER.X, FRONT_IDLER.Z, FRONT_IDLER.R - fInset}, fGround, fY, 0.0f);
            for(const SWheel& sW : ROAD_WHEELS) AddCircle(cTrack, {sW.X, sW.Z, sW.R - fInset}, fGround, fY, 0.0f);
            AddCircle(cTrack, {REAR_SPROCKET.X, REAR_SPROCKET.Z, REAR_SPROCKET.R - fInset}, fGround, fY, 0.0f);
         }
         cCompound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                            new JPH::ConvexHullShapeSettings(cTrack, 0.005f));
      }
      /* Chassis between the tracks. */
      const float fClear = float(BUNKER_CLEARANCE);
      JPH::Array<JPH::Vec3> cBelly;
      for(float fY : {-fInner + 0.005f, fInner - 0.005f}) {
         for(float fS : {-1.0f, 1.0f}) {
            cBelly.push_back(JPH::Vec3(fS * BELLY_FLAT, fY, fGround + fClear));
            cBelly.push_back(JPH::Vec3(fS * 0.5f * CHASSIS_LENGTH, fY,
                                       fGround + fClear + 0.5f * CHASSIS_LENGTH - BELLY_FLAT));
            cBelly.push_back(JPH::Vec3(fS * 0.5f * CHASSIS_LENGTH, fY, fGround + CHASSIS_TOP));
         }
      }
      cCompound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                         new JPH::ConvexHullShapeSettings(cBelly, 0.005f));
      /* Deck over the tracks. */
      cCompound.AddShape(JPH::Vec3(0.0f, 0.0f, fGround + 0.5f * (DECK_BOTTOM + CHASSIS_TOP)), JPH::Quat::sIdentity(),
                         new JPH::BoxShape(JPH::Vec3(0.5f * CHASSIS_LENGTH, 0.5f * float(BUNKER_WIDTH),
                                                     0.5f * (CHASSIS_TOP - DECK_BOTTOM)), 0.01f));
      m_fTrackInner = fInner;
      JPH::ShapeSettings::ShapeResult cBodyResult = cCompound.Create();
      if(cBodyResult.HasError())
         THROW_ARGOSEXCEPTION("Bunker body shape: " << cBodyResult.GetError().c_str());
      JPH::ShapeRefC cBody = cBodyResult.Get();
      const JPH::Vec3 cCoM(0.0f, 0.0f, fGround + COM_HEIGHT);
      JPH::ShapeSettings::ShapeResult cShapeResult =
         JPH::OffsetCenterOfMassShapeSettings(cCoM - cBody->GetCenterOfMass(), cBody).Create();
      if(cShapeResult.HasError())
         THROW_ARGOSEXCEPTION("Bunker body shape: " << cShapeResult.GetError().c_str());
      JPH::BodyCreationSettings cSettings(
         cShapeResult.Get(),
         cPosition, cRotation,
         JPH::EMotionType::Dynamic,
         JoltLayers::MOVING);
      cSettings.mFriction = BUNKER_TRACK_FRICTION;
      cSettings.mEnhancedInternalEdgeRemoval = true;
      /* Each track's contacts stay its own (Jolt would merge contacts of
       * the two track hulls that share a normal into one manifold, which
       * can carry only one belt speed). */
      cSettings.mUseManifoldReduction = false;
      cSettings.mLinearDamping = 0.0f;
      cSettings.mAngularDamping = 0.0f;
      cSettings.mMotionQuality = JPH::EMotionQuality::LinearCast;
      cSettings.mAllowSleeping = false;
      cSettings.mOverrideMassProperties =
         JPH::EOverrideMassProperties::CalculateInertia;
      cSettings.mMassPropertiesOverride.mMass = float(BUNKER_MASS);
      JPH::BodyID cID = CreateBody(cSettings, &sAnchor, cAnchorOffset, JPH::Quat::sIdentity());
      /* Suspension, per track (left first): the front idler, the three road
       * wheels and two contacts on the bottom run between them, the rear
       * sprocket, three contacts on the front belt run and two on the rear
       * one, each on a spring. Road wheels and bottom run cast spheres along
       * body down, idler and sprocket rays (they hang at their place and only
       * bear on what they ride onto), belt runs small spheres along the run's
       * outward normal. All are driven at the belt speed. */
      JPH::VehicleConstraintSettings cVehicle;
      cVehicle.mUp = JPH::Vec3::sAxisZ();
      cVehicle.mForward = JPH::Vec3::sAxisX();
      std::vector<float> vecCast;
      for(float fSide : {1.0f, -1.0f}) {
         auto AddWheel = [&](const SWheel& s_wheel, bool b_road) {
            JPH::WheelSettings* pcW = new JPH::WheelSettings;
            float fTopZ, fTravel;
            if(b_road) {
               /* At rest the spring is compressed by g/(2 pi f)^2. */
               const float fSag = 9.81f / JPH::Square(2.0f * JPH::JPH_PI * SUSPENSION_HZ);
               fTravel = SUSPENSION_TRAVEL;
               fTopZ = s_wheel.Z + fTravel - fSag;
            }
            else {
               /* Idler and sprocket hang at their place and are pushed up
                * by what they ride onto (step tops, rails, rocks). */
               fTravel = END_WHEEL_REACH;
               fTopZ = s_wheel.Z + fTravel;
            }
            pcW->mPosition = JPH::Vec3(s_wheel.X, fSide * fTrackY, fGround + fTopZ);
            pcW->mSuspensionDirection = -JPH::Vec3::sAxisZ();
            pcW->mSteeringAxis = JPH::Vec3::sAxisZ();
            pcW->mWheelUp = JPH::Vec3::sAxisZ();
            pcW->mWheelForward = JPH::Vec3::sAxisX();
            pcW->mSuspensionMinLength = 0.0f;
            pcW->mSuspensionMaxLength = fTravel;
            pcW->mSuspensionSpring = JPH::SpringSettings(JPH::ESpringMode::FrequencyAndDamping,
                                                         SUSPENSION_HZ, SUSPENSION_DAMPING);
            pcW->mRadius = s_wheel.R;
            pcW->mWidth = fTrackW;
            cVehicle.mWheels.push_back(pcW);
            /* Road wheels (and the belt between them) bear on edges under
             * them: sphere casts; idler and sprocket: rays. */
            vecCast.push_back(b_road ? s_wheel.R : 0.0f);
         };
         AddWheel(FRONT_IDLER, false);
         for(const SWheel& sW : ROAD_WHEELS) AddWheel(sW, true);
         {
            /* The bottom run between the road wheels. */
            for(int i = 0; i < 2; ++i)
               AddWheel({0.5f * (ROAD_WHEELS[i].X + ROAD_WHEELS[i + 1].X), ROAD_WHEELS[i].Z, ROAD_WHEELS[i].R}, true);
         }
         AddWheel(REAR_SPROCKET, false);
         /* Belt runs: from the outer road wheel to the idler (front) and to
          * the sprocket (rear), contacts at fractions of the run. */
         auto AddRun = [&](const SWheel& s_a, const SWheel& s_b, bool b_front, float f_frac) {
            const float fUX = s_b.X - s_a.X, fUZ = s_b.Z - s_a.Z, fU = std::sqrt(fUX * fUX + fUZ * fUZ);
            const float fNX = (b_front ? fUZ : -fUZ) / fU, fNZ = (b_front ? -fUX : fUX) / fU;
            const float fPX = s_a.X + fNX * s_a.R + f_frac * (s_b.X + fNX * s_b.R - s_a.X - fNX * s_a.R);
            const float fPZ = s_a.Z + fNZ * s_a.R + f_frac * (s_b.Z + fNZ * s_b.R - s_a.Z - fNZ * s_a.R);
            const float fReach = RUN_RADIUS + RUN_TRAVEL;
            const JPH::Vec3 cN(fNX, 0.0f, fNZ);
            JPH::WheelSettings* pcW = new JPH::WheelSettings;
            pcW->mPosition = JPH::Vec3(fPX - fNX * fReach, fSide * fTrackY, fGround + fPZ - fNZ * fReach);
            pcW->mSuspensionDirection = cN;
            pcW->mSteeringAxis = -cN;
            pcW->mWheelUp = -cN;
            pcW->mWheelForward = JPH::Vec3::sAxisX();
            pcW->mSuspensionMinLength = 0.0f;
            pcW->mSuspensionMaxLength = RUN_TRAVEL;
            pcW->mSuspensionSpring = JPH::SpringSettings(JPH::ESpringMode::FrequencyAndDamping,
                                                         SUSPENSION_HZ, SUSPENSION_DAMPING);
            pcW->mRadius = RUN_RADIUS;
            pcW->mWidth = fTrackW;
            cVehicle.mWheels.push_back(pcW);
            vecCast.push_back(RUN_RADIUS);
         };
         {
            for(float fFrac : {0.3f, 0.65f, 1.0f}) AddRun(ROAD_WHEELS[0], FRONT_IDLER, true, fFrac);
            for(float fFrac : {0.4f, 1.0f}) AddRun(ROAD_WHEELS[2], REAR_SPROCKET, false, fFrac);
         }
      }
      cVehicle.mController = NewBunkerDriveSettings(m_fTrackVelocity);
      JPH::PhysicsSystem& cSystem = GetJoltEngine().GetSystem();
      {
         JPH::BodyLockWrite cLock(cSystem.GetBodyLockInterface(), cID);
         m_pcVehicle = new JPH::VehicleConstraint(cLock.GetBody(), cVehicle);
      }
      m_pcVehicle->SetVehicleCollisionTester(NewBunkerCollisionTester(JoltLayers::MOVING, vecCast));
      cSystem.AddConstraint(m_pcVehicle);
      cSystem.AddStepListener(m_pcVehicle);
      UpdateEntityStatus();
   }

   /****************************************/
   /****************************************/

   CJoltBunkerModel::~CJoltBunkerModel() {
      JPH::PhysicsSystem& cSystem = GetJoltEngine().GetSystem();
      cSystem.RemoveStepListener(m_pcVehicle);
      cSystem.RemoveConstraint(m_pcVehicle);
   }

   /****************************************/
   /****************************************/

   void CJoltBunkerModel::UpdateFromEntityStatus() {
      const Real* pfWheelVelocities = m_cWheeledEntity.GetWheelVelocities();
      m_fTrackVelocity[0] = float(pfWheelVelocities[0]);
      m_fTrackVelocity[1] = float(pfWheelVelocities[1]);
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
      /* Only contacts on a track hull drive (the chassis is passive), each
       * at its own track's belt speed: a belt moves along itself, never
       * sideways, and in a turn the two belts run at different speeds. */
      int nTrack = -1;
      for(const JPH::Vec3& cPoint : c_contact_points) {
         const JPH::Vec3 cLocal = cInverse * JPH::Vec3(
            c_contact_offset + cPoint - c_body.GetCenterOfMassPosition());
         if(std::abs(cLocal.GetY()) < m_fTrackInner) return {};
         /* Above the idler axis the hull is chassis side, not belt. */
         if(cLocal.GetZ() + COM_HEIGHT > FRONT_IDLER.Z) return {};
         const int nSide = cLocal.GetY() > 0.0f ? 0 : 1;
         if(nTrack >= 0 && nSide != nTrack) return {};
         nTrack = nSide;
      }
      /* The belt runs round the hull: at a contact whose outward normal is
       * n (in the side plane) it moves along y x n. */
      JPH::Vec3 cOut = cInverse * -c_support_normal;
      cOut.SetY(0.0f);
      if(cOut.LengthSq() < 0.25f) return {};
      cOut = cOut.Normalized();
      const JPH::Vec3 cBelt(cOut.GetZ(), 0.0f, -cOut.GetX());
      SContactSurfaceVelocity sVelocity;
      sVelocity.Linear = cRotation * (cBelt * m_fTrackVelocity[nTrack]);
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
