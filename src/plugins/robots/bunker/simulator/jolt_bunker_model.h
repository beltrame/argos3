/**
 * @file <argos3/plugins/robots/bunker/simulator/jolt_bunker_model.h>
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef JOLT_BUNKER_MODEL_H
#define JOLT_BUNKER_MODEL_H

namespace argos {
   class CJoltBunkerModel;
   class CBunkerEntity;
   class CWheeledEntity;
}

#include <argos3/plugins/simulator/physics_engines/jolt/jolt_ground_robot_model.h>
#include <Jolt/Core/Reference.h>

namespace JPH {
   class VehicleConstraint;
}

namespace argos {

   class CJoltBunkerModel : public CJoltGroundRobotModel {

   public:

      CJoltBunkerModel(CJoltEngine& c_engine,
                           CBunkerEntity& c_entity);

      virtual ~CJoltBunkerModel();

      /* Belt speed targets of the tracks (and of the hull belts). */
      virtual void UpdateFromEntityStatus() override;

      /* Commanded belt speed (m/s) of track 0 (left) or 1 (right). */
      float TrackVelocity(int n_track) const {
         return m_fTrackVelocity[n_track];
      }

      void UpdateAuxiliaryAnchor(SAnchor& s_anchor);

      /* Contacts of the rigid track hulls (obstacle edges against the
       * track ends, or the hull once the suspension is compressed) take the
       * belt's own motion there (backwards along the bottom, down over the
       * front idler, up over the rear sprocket); the chassis never drives. */
      SContactSurfaceVelocity GetContactSurfaceVelocity(
         const JPH::Body& c_body,
         JPH::Vec3Arg c_support_normal,
         JPH::RVec3Arg c_contact_offset,
         const JPH::ContactPoints& c_contact_points) const override;

   private:

      CBunkerEntity& m_cBunkerEntity;
      CWheeledEntity& m_cWheeledEntity;
      /* Contacts with |y| (body frame) beyond this lie on a track. */
      float m_fTrackInner = 0.0f;
      float m_fTrackVelocity[2] = {0.0f, 0.0f};
      /* The sprung wheels of both tracks and their drive. */
      JPH::Ref<JPH::VehicleConstraint> m_pcVehicle;

      static const Real BUNKER_LENGTH;
      static const Real BUNKER_WIDTH;
      static const Real BUNKER_HEIGHT;
      static const Real BUNKER_MASS;
      static const Real BUNKER_TRACK_GAUGE;
      static const Real BUNKER_CLEARANCE;

   };

}

#endif
