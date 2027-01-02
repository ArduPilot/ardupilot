#pragma once

#include <AP_Common/AP_Common.h>

/*
 * SCurves calculate paths between waypoints (including the corners) using specified speed, acceleration and jerk limits
 *
 * How to use:
 *  1. create three SCurve objects called something like "prev_leg", "this_leg" and "next_leg"
 *  2. call this_leg.calculate_track() to calculate the path from the origin to the destination for the given speed, accel and jerk limits
 *  3. if the vehicle will fly past the destination to another "next destination":
 *        a) call next_leg.calculate_track() with the appropriate arguments
 *        b) set a "fast_waypoint" boolean to true.  this will be passed into "advance_target_along_track()" in the next step
 *     if there is no "next destination"
 *        a) call next_leg.init()
 *        b) set the "fast_waypoint" boolean to false
 *  4. call this_leg.advance_target_along_track() with a small "dt" value and retrieve the resulting target position, velocity and acceleration
 *     Note: the target_pos should be set to the segment's earth frame origin before this function is called
 *  5. pass the target position, velocity and acceleration into the position controller
 *  6. repeat steps 4 and 5 until advance_target_along_track() returns true
 *  7. promote the legs:
 *        a) set prev_leg = this_leg
 *        b) set this_leg = next_leg
 *        c) jump back to step 3
 *
 * Other features:
 *  1. set_speed_max() allows changing the max speeds mid path.  The path will be recalculated
 *  2. set_origin_speed_max() and set_destination_speed_max() allow setting the speed along the path at the beginning and end of the leg
 *     this is used to smoothly integrate with spline segments
 *
 * This library works with any units (meters, cm, etc) as long as they are used consistently.
 *    e.g. if origin and destination are meters, speeds should be in m/s, accel in m/s/s, etc.
 *
 * Terminology:
 *    position: a point in space
 *    velocity: rate of change of position.  aka speed
 *    acceleration: rate of change of speed
 *    jerk: rate of change of acceleration
 *    snap: rate of change of jerk
 *    jerk time: the time (in seconds) for jerk to increase from zero to its maximum value
 *    track: 3D path that the vehicle will follow
 *    path: position, velocity, accel and jerk kinematic profile that this library generates
 */

class SCurve {

public:

    // constructor
    SCurve();

    // initialise and clear the path
    void init();

    // generate a trigonometric track in 3D space from origin to destination along a circular arc of angle arc_rad,
    // or a straight line if the leg is vertical or arc_rad is within 1 degree of zero or a whole number of turns
    void calculate_track(const Vector3p &origin, const Vector3p &destination, float arc_rad,
                         float speed_xy, float speed_up, float speed_down,
                         float accel_xy, float accel_z, float accel_c,
                         float snap_maximum, float jerk_maximum);

    // generate a trigonometric track that follows a circular arc about center_ne
    // total_angle_rad is the signed swept angle and may exceed 2*pi for multiple turns
    // climb_d_m is the net change along the down (D) axis, applied linearly over the arc
    // the arc radius is taken as the distance from origin to center, so the origin lies on the circle
    void calculate_circle_track(const Vector3p &origin, const Vector2f &center_ne,
                                float total_angle_rad, float climb_d_m,
                                float speed_xy, float speed_up, float speed_down,
                                float accel_xy, float accel_z, float accel_c,
                                float snap_maximum, float jerk_maximum);

    // set maximum velocity and re-calculate the path using these limits
    void set_speed_max(float speed_xy, float speed_up, float speed_down);

    // set maximum speed, accel, jerk and snap and re-calculate the path using the existing origin and destination
    // returns false (and leaves the path unchanged) if the path has already started or is zero length
    bool set_limits(float speed_xy, float speed_up, float speed_down,
                    float accel_xy, float accel_z, float accel_c,
                    float snap_maximum, float jerk_maximum);

    // set the maximum vehicle speed at the origin
    // returns the expected speed at the origin which will always be equal or lower than speed
    float set_origin_speed_max(float speed);

    // set the maximum vehicle speed at the destination
    void set_destination_speed_max(float speed);

    // move target location along path from origin to destination
    // prev_leg and next_leg - the paths before and after this path
    // wp_radius - max distance from the waypoint at the apex of the turn
    // accel_corner - max acceleration that the aircraft may use during the corner
    // fast_waypoint - true if vehicle will not stop at end of this leg
    // dt - the time increment the vehicle will move along the path
    // target_pos - set to this segment's origin and it will be updated to the current position target
    // target_vel and target_accel - updated with new targets
    // returns true when this leg has finished, or on a fast waypoint once the target is half way through the blend onto next_leg
    bool advance_target_along_track(SCurve &prev_leg, SCurve &next_leg, float wp_radius, float accel_corner, bool fast_waypoint, float dt, Vector3p &target_pos, Vector3f &target_vel, Vector3f &target_accel) WARN_IF_UNUSED;

    // time has reached the end of the sequence, or a leg that ends at speed has reached its destination
    bool finished() const WARN_IF_UNUSED;

    // return the vector from the origin to the destination
    // (for an arc segment this is the chord between the endpoints, not the path flown)
    const Vector3f& get_origin_to_destination() const WARN_IF_UNUSED { return seg_delta; };

    // return the direction of travel at the destination, with the length of the path flown
    // (the vector from the origin to the destination for a straight segment)
    Vector3f get_destination_direction() const WARN_IF_UNUSED;

    // return the angle swept around the arc so far, in radians, unsigned and unwrapped so it
    // grows past 2*pi on a multi-turn arc.  returns zero for a straight segment
    float get_arc_angle_covered_rad() const WARN_IF_UNUSED;

    // calculate the segment times for the trigonometric S-Curve path defined by:
    // Sm - maximum value of the snap profile
    // Jm - maximum value of the raised cosine jerk profile
    // V0 - initial velocity magnitude
    // Am - maximum constant acceleration
    // Vm - maximum constant velocity
    // L - Length of the path
    // Jm_out is the peak jerk used, lower than Jm when Am, the speed change or L is too small for a full jerk pulse,
    // with the jerk time shortened so the snap stays at Sm
    // tj_out, t2_out, t4_out, t6_out are the segment durations needed to achieve the kinematic path specified by the input variables
    // this is an internal function, static for test suite
    static void calculate_path(float Sm, float Jm, float V0, float Am, float Vm, float L, float &Jm_out, float &tj_out, float &t2_out, float &t4_out, float &t6_out);

private:

    // increment time and add the position, velocity and acceleration relative to the origin to pos, vel and accel
    void move_from_pos_vel_accel(float dt, Vector3p &pos, Vector3f &vel, Vector3f &accel);

    // increment time and add the position, velocity and acceleration relative to the destination to pos, vel and accel
    void move_to_pos_vel_accel(float dt, Vector3p &pos, Vector3f &vel, Vector3f &accel);

    // add the position, velocity and acceleration relative to the origin at time t to pos, vel and accel
    void move_from_time_pos_vel_accel(float t, Vector3p &pos, Vector3f &vel, Vector3f &accel);

    // project the straight-line S-curve motion profile onto the active track segment
    // converts scalar S-curve kinematics (A1, V1, P1) into 3D position, velocity and acceleration
    // along either a circular arc or straight segment
    void project_scurve_onto_track(float scurve_A1, float scurve_V1, float scurve_P1, Vector3p &pos, Vector3f &vel, Vector3f &accel);

    // get desired maximum speed along track
    float get_speed_along_track() const WARN_IF_UNUSED { return vel_max; }

    // get desired maximum acceleration along track
    float get_accel_along_track() const WARN_IF_UNUSED { return accel_max; }

    // get maximum vertical acceleration
    float get_accel_z_max() const WARN_IF_UNUSED { return accel_z_max; }

    // return the current time elapsed
    float get_time_elapsed() const WARN_IF_UNUSED { return time; }

    // time at the end of the sequence
    float time_end() const WARN_IF_UNUSED;

    // time left before sequence will complete
    float get_time_remaining() const WARN_IF_UNUSED;

    // time when acceleration section of the sequence will complete
    float get_accel_finished_time() const WARN_IF_UNUSED;

    // return true if the sequence is braking to a stop
    bool braking() const WARN_IF_UNUSED;

    // return time offset used to initiate the turn onto leg
    float time_accel_end() const WARN_IF_UNUSED;

    // return time offset used to initiate the turn from leg
    float time_decel_start() const WARN_IF_UNUSED;

    // increment the internal time
    void advance_time(float dt);

    // calculate the jerk, acceleration, velocity and position at time t
    void get_jerk_accel_vel_pos_at_time(float time_now, float &Jt_out, float &At_out, float &Vt_out, float &Pt_out) const;

    // calculate the jerk, acceleration, velocity and position at time t when running the constant jerk time segment
    void calc_javp_for_segment_const_jerk(float time_now, float J0, float A0, float V0, float P0, float &Jt, float &At, float &Vt, float &Pt) const;

    // Calculate the jerk, acceleration, velocity and position at time t when running the increasing jerk magnitude time segment based on a raised cosine profile
    void calc_javp_for_segment_incr_jerk(float time_now, float tj, float Jm, float A0, float V0, float P0, float &Jt, float &At, float &Vt, float &Pt) const;

    // Calculate the jerk, acceleration, velocity and position at time t when running the decreasing jerk magnitude time segment based on a raised cosine profile
    void calc_javp_for_segment_decr_jerk(float time_now, float tj, float Jm, float A0, float V0, float P0, float &Jt, float &At, float &Vt, float &Pt) const;

    // generate the segments of a path of length seg_length that starts and ends at rest
    void add_segments();

    // generate three time segments forming the jerk profile
    void add_segments_jerk(uint8_t &seg_pnt, float tj, float Jm, float Tcj);

    // generate constant jerk time segment
    void add_segment_const_jerk(uint8_t &seg_pnt, float tj, float J0);

    // generate increasing jerk magnitude time segment based on a raised cosine profile
    void add_segment_incr_jerk(uint8_t &seg_pnt, float tj, float Jm);

    // generate decreasing jerk magnitude time segment based on a raised cosine profile
    void add_segment_decr_jerk(uint8_t &seg_pnt, float tj, float Jm);

    // extend the constant velocity segment so the deceleration finishes at target_pos
    void extend_const_vel_to(float target_pos);

    // fill segment[first..last] with zero-delta constant-jerk segments anchored to segment[src]
    void fill_empty_segments(uint8_t first, uint8_t last, uint8_t src);

    // calculate the deceleration from speed V0 to V1, with no limit on its length, and return the distance it covers
    float calc_decel(float V0, float V1, float &Jm_out, float &tj_out, float &t2_out, float &t4_out, float &t6_out) const;

    // replace segments 8 to 22 with a speed change to vel_max and a deceleration to vel_end that ends at the destination
    // a speed change that does not fit is not made, and the path is kept as it is
    void add_speed_change_segments(float vel_end);

    // replace segments 15 to 22 with the cruise and a deceleration to vel_end that ends at the destination
    // returns false if the deceleration does not fit and ends past the destination
    bool add_decel_segments(float vel_end);

    // populate the canonical straight-segment geometry from seg_delta
    void set_straight_geometry();

    // populate the canonical arc geometry (center relative to origin, radius and signed swept angle)
    // seg_delta (its vertical component) must already be set
    void set_arc_geometry(const Vector2f &center_ne_rel, float radius, float angle_rad);

    // build the jerk-limited profile from the already-configured geometry and the given limits
    void generate_path(float speed_xy, float speed_up, float speed_down,
                        float accel_xy, float accel_z, float accel_c,
                        float snap_maximum, float jerk_maximum);

    // return true if the curve is valid.  Used to identify and protect against code errors
    bool valid() const WARN_IF_UNUSED;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // debugging messages
    void debug() const;
#endif

    // segment types
    enum class SegmentType {
        CONSTANT_JERK,
        POSITIVE_JERK,
        NEGATIVE_JERK
    };

    // add single segment
    void add_segment(uint8_t &seg_pnt, float end_time, SegmentType seg_type, float jerk_ref, float end_accel, float end_vel, float end_pos);

    // members
    float snap_max;     // maximum snap magnitude
    float jerk_max;     // maximum jerk magnitude
    float accel_max;    // maximum acceleration magnitude
    float accel_c_max;  // maximum cornering acceleration magnitude
    float accel_z_max;  // maximum vertical acceleration magnitude
    float vel_max;      // maximum velocity magnitude
    float time;         // time that defines position on the path

    // segment 0 is the initial segment and holds the vehicle's initial position and velocity
    // segments 1 to 7 are the acceleration segments
    // segments 8 to 14 are the speed change segments
    // segment 15 is the constant velocity segment
    // segments 16 to 22 are the deceleration segments
    const static uint8_t segments_max = 23; // maximum number of time segments

    uint8_t num_segs;       // number of time segments being used
    struct {
        float jerk_ref;     // jerk of a constant jerk segment, or the peak jerk of an increasing or decreasing jerk segment
        SegmentType seg_type;   // segment type (jerk is constant, increasing or decreasing)
        float end_time;     // final time value for segment
        float end_accel;    // final acceleration value for segment
        float end_vel;      // final velocity value for segment
        float end_pos;      // final position value for segment
    } segment[segments_max];

    bool is_arc_segment;    // true if this segment is a circular arc, false if straight line
    Vector3f seg_delta;     // total displacement vector from start to end point (NED frame)
    float seg_length;       // 3D length of the path, sqrt(horizontal arc length^2 + vertical change^2)

    struct {
        float angle_rad;    // signed central angle of the arc [rad] (+CW, -CCW viewed from above), 0 = straight
        float length_ne;    // horizontal arc length along the circle (R * |theta|)
        float radius_ne;    // arc radius
        Vector2f center_ne; // center of the circle in local NE plane, relative to start point
    } arc;
};
