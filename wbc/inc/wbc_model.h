/** wbc_model.h - its figure as static arrays: written by host/tools/cores/model.py, not by hand. */
#ifndef WBC_MODEL_H
#define WBC_MODEL_H

/** Links, link 0 the floating pelvis; the robot's degrees of freedom, 6 of them the pelvis's:
    link k > 0 is u[5 + k]; the drives and the held joints, as links. */
#define WBC_LINKS 36
#define WBC_N 41
#define WBC_DRIVEN 23
#define WBC_HELD 4
#define WBC_BUFFERS 16
#define WBC_LOOP 41

/** The world's gravity, m/s^2, down its y: -wbc_gravity[1] where a constant is asked. */
#define WBC_GRAVITY 9.81

/** A link's kind (wbc_kind). */
#define WBC_FREE 0
#define WBC_IS_DRIVEN 1
#define WBC_IS_HELD 2

/** Whole-body loop table indices (wbc_loop). */
#define WBC_LOOP_MU 0
#define WBC_LOOP_MARGIN_M 1
#define WBC_LOOP_SLACK 2
#define WBC_LOOP_HEIGHT_BAND 3
#define WBC_LOOP_LIMIT_S 4
#define WBC_LOOP_STOP_RAD 5
#define WBC_LOOP_CONTACT_K 6
#define WBC_LOOP_HELD_K 7
#define WBC_LOOP_CLAMP_SHARE 8
#define WBC_LOOP_NEAR 9
#define WBC_LOOP_TURN_KP 10
#define WBC_LOOP_TURN_KD 11
#define WBC_LOOP_POSTURE_KP 12
#define WBC_LOOP_POSTURE_KD 13
#define WBC_LOOP_SWING_KP 14
#define WBC_LOOP_SWING_KD 15
#define WBC_LOOP_MOMENTUM_K 16
#define WBC_LOOP_TURN_W 17
#define WBC_LOOP_MOMENTUM_W 18
#define WBC_LOOP_POSTURE_W 19
#define WBC_LOOP_TORQUE_W 20
#define WBC_LOOP_FORCE_W 21
#define WBC_LOOP_HEIGHT_W 22
#define WBC_LOOP_FOLD_W 23
#define WBC_LOOP_EDGE_M 24
#define WBC_LOOP_YAW_M 25
#define WBC_LOOP_DAMP 26
#define WBC_LOOP_W_COM 27
#define WBC_LOOP_W_TURN 28
#define WBC_LOOP_W_SWING 29
#define WBC_LOOP_W_KNEE 30
#define WBC_LOOP_W_POSTURE 31
#define WBC_LOOP_W_HEIGHT 32
#define WBC_LOOP_W_MOMENT 33
#define WBC_LOOP_W_FOLD 34
#define WBC_LOOP_W_STOP 35
#define WBC_LOOP_W_PART 36
#define WBC_LOOP_W_AIR 37
#define WBC_LOOP_W_PIN 38
#define WBC_LOOP_W_KEEP 39
#define WBC_LOOP_W_STILL 40

extern const int    wbc_parent[WBC_LINKS];   /**< a link's parent; -1, the world, under the pelvis */
extern const double wbc_x[WBC_LINKS][12];    /**< its frame at rest in the parent's: R by rows, then p */
extern const double wbc_s[WBC_LINKS][6];     /**< its screw in its own frame, (w, v) */
extern const double wbc_mass[WBC_LINKS];     /**< the mass it carries, kg */
extern const double wbc_com[WBC_LINKS][3];   /**< its centre, in its frame */
extern const double wbc_about[WBC_LINKS][6]; /**< its inertia about it, its frame's axes: xx, xy, xz, yy, yz, zz */
extern const double wbc_armature[WBC_LINKS]; /**< the rotor's through the box, kg m^2 */
extern const double wbc_stop[WBC_LINKS][2];  /**< its stops, rad; lo > hi: none */
extern const double wbc_passive[WBC_LINKS][3]; /**< its spring N m/rad, damper N m s/rad, rest rad */
extern const int    wbc_kind[WBC_LINKS];     /**< free, driven or held */
extern const double wbc_clamp[WBC_LINKS];    /**< its drive's clamp, N m; 0 undriven */
extern const double wbc_peak[WBC_LINKS];     /**< its drive's peak at its board's amps, N m */
extern const double wbc_kt[WBC_LINKS];       /**< its drive's N m an ampere at the joint */
extern const int    wbc_pair[WBC_LINKS];     /**< the link sharing its rods + 1, negative on the second; 0 alone */
extern const int    wbc_driven[WBC_DRIVEN];  /**< the drives' links, in the drives' order */
extern const int    wbc_held[WBC_HELD];      /**< the held joints' links */
extern const int    wbc_sole[2];             /**< the feet's links, left and right */
extern const int    wbc_knee[2];             /**< the knees' links */
extern const int    wbc_buffer_link[WBC_BUFFERS]; /**< the master insert's buffers: each one's link */
extern const double wbc_buffer_stop[WBC_BUFFERS][2]; /**< its stop rad and side, 1 a low end */
extern const double wbc_buffer[4];           /**< their width rad, stiffness 1/s^2, damping 1/s, reach s */
extern const double wbc_loop[WBC_LOOP];      /**< [gait.loop] gains, bounds and weights */
extern const int    wbc_trunk;               /**< the trunk's link */
extern const double wbc_sole_at[3];          /**< a sole's middle, in its foot's frame */
extern const double wbc_sole_corner[4][3];   /**< its corners */
extern const double wbc_total_mass;          /**< kg */
extern const double wbc_gravity[3];          /**< m/s^2, world frame */
extern const double wbc_stand_base[12];     /**< the robot's stand: the pelvis's frame, R by rows, then p */
extern const double wbc_stand_q[WBC_N - 6]; /**< and the hinges' angles, rad */
extern const char *const wbc_name[WBC_LINKS]; /**< the joint's name */

#endif
