/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  State Space simulator class
*/

#pragma once

#include "SIM_Aircraft.h"
#include <AP_JSON/AP_JSON.h>
#include <vector>

namespace SITL {

/*
  a State Space dynamics model simulator.  This holds everything common
  to the vehicle types; the subclasses supply the equations of motion.
 */
class StateSpace : public Aircraft {
public:
    StateSpace(const char *frame_str);

    /* update model by one time step */
    void update(const struct sitl_input &input) override;

protected:

    enum class VarType {
        FLOAT,
        UINT16_T
    };

    struct json_search {
        const char *label;
        void *ptr;
        VarType t;
    };

    // inputs to the state space model
    struct ControlInputs {
        float roll;
        float pitch;
        float collective;  // throttle on a multirotor
        float yaw;
    };

    // turn servo outputs into control inputs
    virtual void get_control_inputs(const struct sitl_input &input, ControlInputs &controls) = 0;

    // run the equations of motion; must set accel_body and rot_accel (rad/s/s, body frame)
    virtual void calculate_forces(const struct sitl_input &input, const ControlInputs &controls, float dt, Vector3f &rot_accel) = 0;

    virtual void add_frame_vars(std::vector<json_search> &vars) = 0;
    void add_frame_var(std::vector<json_search> &vars, const char *label, float &param);
    void load_frame_params(const char *frame_str);

private:

    void apply_time_delays(ControlInputs &controls, float dt);
    void Log_Write_SimData(float dlong, float dlat, float dthr, float dped);

    uint64_t last_calc_us;

    struct servos_stored {
        float servo1;
        float servo2;
    };
    float _servos_delayed_rp[2];
    ObjectBuffer<servos_stored> *servos_stored_buffer;
    void push_to_buffer_rp(const ControlInputs &controls);
    void pull_from_buffer_rp(float servos_delayed_rp[2]);

    struct servo_stored {
        float servo;
    };
    // PED
    float _servo_delayed_ped;
    ObjectBuffer<servo_stored> *servo_stored_ped_buffer;
    void push_to_buffer_ped(const ControlInputs &controls);
    void pull_from_buffer_ped(float &servo_delayed);

    // COL
    float _servo_delayed_col;
    ObjectBuffer<servo_stored> *servo_stored_col_buffer;
    void push_to_buffer_col(const ControlInputs &controls);
    void pull_from_buffer_col(float &servo_delayed);

    void parse_float(AP_JSON::value val, const char* label, float &param);

protected:

    const struct Model {

        float Ma1s = 0;
        float Lb1s = 0;
        float Xa1s = 0;
        float Yb1s = 0;
        float Mu = 0;
        float Mv = 0;
        float Mq = 0;
        float Mp = 0;
        float Lu = 0;
        float Lv = 0;
        float Lp = 0;
        float Lq = 0;
        float Lr = 0;
        float Xu = 0;
        float Yv = 0;
        float Yr = 0;
        float Yp = 0;
        float Zw = 0;
        float Nr = 0;
        float Nw = 0;
        float Nv = 0;
        float Ncol = 0;
        float Mlon = 0;
        float Mlat = 0;
        float Llon = 0;
        float Llat = 0;
        float Nped = 0;
        float Xlon = 0;
        float Ylat = 0;
        float Zcol = 0;
        float time_delay_rp = 0;
        float time_delay_ped = 0;
        float time_delay_col = 0;
        float Lag = 0;
        float Lead = 0;
        float tf = 0;
        float Lfa1s = 0;
        float Mfb1s = 0;
        float Lflt = 0;
        float Lflg = 0;
        float Mflt = 0;
        float Mflg = 0;
        float hover_lean = 0;
        float nominal_rpm = 0;
        float coll_max = 0;
        float coll_min = 0;
        float coll_hover = 0;
        float thr_hover = 0;

    } default_model;

    struct Model model;
};

/*
  a helicopter State Space model
 */
class StateSpace_Heli : public StateSpace {
public:
    StateSpace_Heli(const char *frame_str);

    /* static object creator */
    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW StateSpace_Heli(frame_str);
    }

    // desired spool states
    enum class motor_state : uint8_t {
        SHUT_DOWN = 0,              // all motors should move to stop
        IDLE = 1,            // all motors should move to ground idle
        AUTOROTATION = 2,     // motors should move to being a state where throttle is constrained to allow autorotation (e.g. by start up procedure)
        THROTTLE_UNLIMITED = 3,     // motors should move to being a state where throttle is unconstrained (e.g. by start up procedure)
    };

protected:
    void get_control_inputs(const struct sitl_input &input, ControlInputs &controls) override;
    void calculate_forces(const struct sitl_input &input, const ControlInputs &controls, float dt, Vector3f &rot_accel) override;
    void add_frame_vars(std::vector<json_search> &vars) override;

private:
    void update_rotor_dynamics(Vector3f gyros, Vector2f ctrl_pos, Vector2f &tpp_angle, float dt);
    float update_rpm(float curr_rpm, float throttle, float nom_rpm, float dt);

    float hover_coll = 0.5f;
    Vector2f _tpp_angle;

    // rotor speed state
    float rotor_runup_output;
    motor_state motor_state;
};

/*
  a multirotor State Space model
 */
class StateSpace_Multi : public StateSpace {
public:
    StateSpace_Multi(const char *frame_str);

    /* static object creator */
    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW StateSpace_Multi(frame_str);
    }

protected:
    void get_control_inputs(const struct sitl_input &input, ControlInputs &controls) override;
    void calculate_forces(const struct sitl_input &input, const ControlInputs &controls, float dt, Vector3f &rot_accel) override;
    void add_frame_vars(std::vector<json_search> &vars) override;

private:
    // control inputs lagged by the motor response
    float Dlonlag;
    float Dlatlag;
    float Dcollag;
    float Dpedlag;
};

} // namespace SITL
