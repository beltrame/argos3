/**
 * @file <argos3/plugins/robots/bunker/simulator/jolt_bunker_drive.h>
 *
 * The Bunker's track drive on Jolt's vehicle constraint (sprung wheels).
 * Compiled without RTTI, like Jolt: it derives from Jolt classes.
 *
 * @author Giovanni Beltrame - <giovanni.beltrame@polymtl.ca>
 */

#ifndef JOLT_BUNKER_DRIVE_H
#define JOLT_BUNKER_DRIVE_H

#include <vector>

namespace JPH {
   class VehicleControllerSettings;
   class VehicleCollisionTester;
}

namespace argos {

   /* Track-ground friction: the datasheet's 36 deg climbing grade needs
    * mu >= tan 36 = 0.73. */
   constexpr float BUNKER_TRACK_FRICTION = 0.75f;

   /* Controller settings for a vehicle constraint whose wheels are listed
    * left track first, then right track, in equal numbers. pf_track_velocity
    * points at the commanded belt speeds (m/s, left, right); it must outlive
    * the constraint. */
   JPH::VehicleControllerSettings* NewBunkerDriveSettings(const float* pf_track_velocity);

   /* Wheel contact tester: wheel i casts a sphere of radius vec_radius[i]
    * along its suspension (it bears on edges within that sphere), or a ray
    * when vec_radius[i] is 0 (it bears on what lies right under it). Object
    * layer un_layer, up = +z. */
   JPH::VehicleCollisionTester* NewBunkerCollisionTester(unsigned short un_layer,
                                                         const std::vector<float>& vec_radius);

}

#endif
