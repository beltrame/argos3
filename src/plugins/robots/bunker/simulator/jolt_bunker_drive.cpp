/**
 * @file <argos3/plugins/robots/bunker/simulator/jolt_bunker_drive.cpp>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#include "jolt_bunker_drive.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleController.h>

#include <algorithm>
#include <cmath>

namespace argos {

   namespace {

      /* Motor power per track (datasheet: two 650 W motors): the belt force
       * is at most 650 W / belt speed (433 N at the 1.5 m/s top speed = 150 kg
       * g sin 36 / 2, the datasheet's grade); at low speed traction (friction
       * times load, per wheel) is the limit. */
      constexpr float TRACK_POWER = 650.0f;
      constexpr float TRACK_MIN_SPEED = 0.1f;
      /* Mass equivalent of a track's drivetrain (motor, gearbox, belt) at the
       * belt (estimate: the vehicle's mass). */
      constexpr float TRACK_MASS = 150.0f;

      /* A sprung wheel that knows the friction with the ground it touches. */
      class CBunkerWheel : public JPH::Wheel {
      public:
         explicit CBunkerWheel(const JPH::WheelSettings& c_settings) : JPH::Wheel(c_settings) {}
         void UpdateFriction(JPH::uint un_index, const JPH::VehicleConstraint& c_vehicle) {
            if(mContactBody == nullptr) { Friction = 0.0f; return; }
            float fLongitudinal = BUNKER_TRACK_FRICTION, fLateral = BUNKER_TRACK_FRICTION;
            c_vehicle.GetCombineFriction()(un_index, fLongitudinal, fLateral, *mContactBody, mContactSubShapeID);
            Friction = fLongitudinal;
         }
         float Friction = 0.0f;
      };

      /* Two belts, each a velocity servo on the commanded belt speed whose
       * force is limited by its motor (TRACK_POWER) and, wheel by wheel,
       * by friction times the wheel's suspension load; sideways the wheels
       * hold by friction. The structure of Jolt's TrackedVehicleController
       * without its engine and gearbox (the Bunker has one electric motor per
       * track). */
      class CBunkerDrive : public JPH::VehicleController {
      public:
         CBunkerDrive(JPH::VehicleConstraint& c_vehicle, const float* pf_track_velocity) :
            JPH::VehicleController(c_vehicle), m_pfTrackVelocity(pf_track_velocity) {}

      protected:
         JPH::Wheel* ConstructWheel(const JPH::WheelSettings& c_settings) const override {
            return new CBunkerWheel(c_settings);
         }

         bool AllowSleep() const override { return false; }

         void PreCollide(float, JPH::PhysicsSystem&) override {}

         void PostCollide(float f_dt, JPH::PhysicsSystem&) override {
            JPH::Wheels& vecWheels = mConstraint.GetWheels();
            for(JPH::uint i = 0; i < vecWheels.size(); ++i)
               static_cast<CBunkerWheel*>(vecWheels[i])->UpdateFriction(i, mConstraint);
            /* The motors bring the belts back toward the commanded speed, at
             * most at their power. */
            for(int s = 0; s < 2; ++s) {
               const float fForce = TRACK_POWER / std::max(std::abs(m_fBelt[s]), TRACK_MIN_SPEED);
               const float fMaxStep = fForce / TRACK_MASS * f_dt;
               m_fBelt[s] += JPH::Clamp(m_pfTrackVelocity[s] - m_fBelt[s], -fMaxStep, fMaxStep);
            }
         }

         bool SolveLongitudinalAndLateralConstraints(float) override {
            bool bImpulse = false;
            JPH::Wheels& vecWheels = mConstraint.GetWheels();
            const JPH::uint unHalf = JPH::uint(vecWheels.size()) / 2;
            for(JPH::uint i = 0; i < vecWheels.size(); ++i) {
               CBunkerWheel* pcW = static_cast<CBunkerWheel*>(vecWheels[i]);
               if(!pcW->HasContact()) continue;
               float& fBelt = m_fBelt[i < unHalf ? 0 : 1];
               /* The belt pushes until the ground moves under the wheel at
                * the belt speed, as far as friction and the belt's inertia
                * allow; the belt slows by what it gave. */
               const float fMax = pcW->Friction * pcW->GetSuspensionLambda();
               const JPH::Vec3 cRelative =
                  mConstraint.GetVehicleBody()->GetPointVelocity(pcW->GetContactPosition()) -
                  pcW->GetContactPointVelocity();
               const float fGround = cRelative.Dot(pcW->GetContactLongitudinal());
               const float fPrevious = pcW->GetLongitudinalLambda();
               const float fLambda = JPH::Clamp(fPrevious + (fBelt - fGround) * TRACK_MASS, -fMax, fMax);
               bImpulse |= pcW->SolveLongitudinalConstraintPart(mConstraint, fLambda, fLambda);
               fBelt -= (pcW->GetLongitudinalLambda() - fPrevious) / TRACK_MASS;
            }
            for(JPH::Wheel* pcW : vecWheels) {
               if(!pcW->HasContact()) continue;
               const float fMax = static_cast<CBunkerWheel*>(pcW)->Friction * pcW->GetSuspensionLambda();
               bImpulse |= pcW->SolveLateralConstraintPart(mConstraint, -fMax, fMax);
            }
            return bImpulse;
         }

         void SaveState(JPH::StateRecorder&) const override {}
         void RestoreState(JPH::StateRecorder&) override {}
#ifdef JPH_DEBUG_RENDERER
         void Draw(JPH::DebugRenderer*) const override {}
#endif

      private:
         const float* m_pfTrackVelocity;
         /* Belt speeds (m/s), left and right. */
         float m_fBelt[2] = {0.0f, 0.0f};
      };

      class CBunkerDriveSettings : public JPH::VehicleControllerSettings {
      public:
         explicit CBunkerDriveSettings(const float* pf_track_velocity) :
            m_pfTrackVelocity(pf_track_velocity) {}
         void SaveBinaryState(JPH::StreamOut&) const override {}
         void RestoreBinaryState(JPH::StreamIn&) override {}
         JPH::VehicleController* ConstructController(JPH::VehicleConstraint& c_vehicle) const override {
            return new CBunkerDrive(c_vehicle, m_pfTrackVelocity);
         }
      private:
         const float* m_pfTrackVelocity;
      };

   }

   JPH::VehicleControllerSettings* NewBunkerDriveSettings(const float* pf_track_velocity) {
      return new CBunkerDriveSettings(pf_track_velocity);
   }

}
