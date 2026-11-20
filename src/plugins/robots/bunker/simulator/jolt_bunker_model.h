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

namespace argos {

   class CJoltBunkerModel : public CJoltGroundRobotModel {

   public:

      CJoltBunkerModel(CJoltEngine& c_engine,
                           CBunkerEntity& c_entity);

      virtual ~CJoltBunkerModel() {}

      /* Set contact-surface drive targets without overriding chassis motion. */
      virtual void UpdateFromEntityStatus() override;

      void UpdateAuxiliaryAnchor(SAnchor& s_anchor);

      /* Only the two track hulls drive: each contact on a track takes the
       * belt's own motion there (backwards along the bottom, down over the
       * front sprocket, up over the rear one); the chassis never drives. */
      SContactSurfaceVelocity GetContactSurfaceVelocity(
         const JPH::Body& c_body,
         JPH::Vec3Arg c_support_normal,
         JPH::RVec3Arg c_contact_offset,
         const JPH::ContactPoints& c_contact_points) const override;

   private:

      CBunkerEntity& m_cBunkerEntity;
      CWheeledEntity& m_cWheeledEntity;

      static const Real BUNKER_LENGTH;
      static const Real BUNKER_WIDTH;
      static const Real BUNKER_HEIGHT;
      static const Real BUNKER_MASS;
      static const Real BUNKER_TRACK_GAUGE;
      static const Real BUNKER_CLEARANCE;

   };

}

#endif
