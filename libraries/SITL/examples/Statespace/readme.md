# State-space SITL simulation

The state-space SITL backend simulates a vehicle from a JSON file of stability
and control derivatives. This allows users to implement state-space models by 
adding a JSON file with their specific model stability and control derivatives.
The important thing to note for this implementation is inputs to the equations 
of motion.  Instead of calculating forces from individual motor or rotor outputs,
it uses the roll, pitch, yaw, and throttle/collective inputs sent to the motors
class as inputs to the state-space equations. The motors library is intentionally
bypassed and therefore the user must set parameters a specific way to preserve and
pass through the motor's class inputs. It is still used to mix the controls; the
example parameter files configure that mix so the state-space model can reconstruct
the intended inputs.

The structure of the state-space models for both the multirotor and helicopter along
with derivative definitions and units are provided in below.  Examples are discussed
to show how to make the necessary parameter settings and run the models in a
a linux environment.

## State-space Derivative Definitions and Model Structure

### States
u, v, w - longitudinal, lateral, and vertical body frame velocity in m/s
p, q, r - roll, pitch, and yaw body frame angular rates in rad/s
lat, lon, ped, col - roll, pitch, yaw and vertical control inputs
  lat, lon, and ped are -1 to 1 and col is 0 to 1

### Derivatives (all are shown for completeness but may not be in equation)
Xu, Xv, Xw, Xp, Xq, Xr - longitudinal axis stability derivatives in 1/s or m/s^2/rad/s
Yu, Yv, Yw, Yp, Yq, Yr - lateral axis stability derivatives in 1/s or m/s^2/rad/s
Zu, Zv, Zw, Zp, Zq, Zr - vertical axis stability derivatives in 1/s or m/s^2/rad/s

Lu, Lv, Lw, Lp, Lq, Lr - roll axis stability derivatives in rad/s^2/m/s or 1/s
Mu, Mv, Mw, Mp, Mq, Mr - pitch axis stability derivatives in rad/s^2/m/s or 1/s
Nu, Nv, Nw, Np, Nq, Nr - yaw axis stability derivatives in rad/s^2/m/s or 1/s

Xlat, Xlon, Xped, Xvert - longitudinal axis control derivatives m/s^2/unit input
Ylat, Ylon, Yped, Yvert - lateral axis control derivatives m/s^2/unit input
Zlat, Zlon, Zped, Zvert - vertical axis control derivatives m/s^2/unit input

Llat, Llon, Lped, Lvert - roll axis control derivatives rad/s^2/unit input
Mlat, Mlon, Mped, Mvert - pitch axis control derivatives rad/s^2/unit input
Nlat, Nlon, Nped, Nvert - yaw axis control derivatives rad/s^2/unit input

### helicopter specific states and derivatives
a1s, b1s - rotor longitudinal and lateral flapping in rad
Xa1s, Yb1s - aircraft longitudinal and lateral axis rotor flapping derivatives in m/s^2/rad
Ma1s, Lb1s - aircraft pitch and roll axis rotor flapping derivatives in rad/s^2/rad
Mfb1s, Lfa1s- rotor pitch and roll axis coupling derivative
Mflg, Mflt, Lflg, Lflt - rotor control input derivatives
tf - rotor flapping time constant in seconds
hover_lean - roll attitude for no drift hover in deg

### multirotor states and specific inputs
dlatlag, dlonlag, dpedlag, dverlag - lagged states for control inputs
Lag - lag cutoff frequency for motor response in rad/s
Lead - lead cutoff frequency for torque response in rad/s

### control time delay
These parameters set the control time delay.  These are given in milliseconds.
time_delay_rp - time delay for roll and pitch control inputs
time_delay_ped - time delay for yaw control inputs
time_delay_col - time delay for vertical control inputs

### Multirotor Model Structure
The multirotor state space equations of motion are given below
  
    roll accel = Lv * v + Lp * p + Llat * Dlatlag
    pitch accel = Mu * u + Mq * q + Mlon * Dlonlag
    yaw accel = Nr * r + (Nped - Lag * Lead) * Dpedlag + Lag * Lead * _yaw_in

    lateral accel = Yv * v + Ylat * Dlatlag
    longitudinal accel = Xu * u + Xlon * Dlonlag
    vertical accel = Zcol * (Dcollag - hover throttle) - 9.81 + Zw * w

equations for lagged control inputs for modeling motor response

    Dlatlag_dot = -Lag * Dlatlag + Lag * _roll_in
    Dlonlag_dot = -Lag * Dlonlag + Lag * _pitch_in
    Dcollag_dot = -Lag * Dcollag + Lag * _throttle_in
    Dpedlag_dot = -Lag * Dpedlag + Lag * _yaw_in

### Helicopter Model Structure
The helicopter can be modeled in two ways however any combination of these models could be used as the equations
in the code include all of the terms from both model methods for modeling a helicopter.  Regardless of the model used,
a flapping time constant, tf, must be provided for the helicopter model to work correctly.  The flapping time constant is 
used to model the rotor dynamics and if this is unknown for the the helicopter being modeled then 50 milliseconds would 
be a reasonable estimate.

Without a rotor model

    roll accel = Lu * u + Lv * v + Lq * q + Lp * p + Lr * r + Llon * _pitch_in + Llat * _roll_in
    pitch accel = Mu * u + Mv * v + Mq * q + Mp * p + Mlon * _pitch_in + Mlat * _roll_in
    yaw accel = Nv * v + Nw * w + Nr * r + Ncol * (_coll_in - hover_coll) + Nped * _yaw_in

    lateral accel = Yv * v + Yp * p + Ylat * _roll_in - hover_lean * 9.81
    longitudinal accel = Xu * u + Xlon * _pitch_in
    vertical accel = Zcol * (_coll_in - hover coll) - 9.81 + Zw * w

With a rotor model

    roll accel = Lu * u + Lv * v + Lb1s * b1s
    pitch accel = Mu * u + Mv * v + Ma1s * a1s
    yaw accel = Nv * v + Nw * w + Nr * r + Ncol * (_coll_in - hover_coll) + Nped * _yaw_in

    lateral accel = Yv * v + Yp * p  + Yb1s * b1s - hover_lean * 9.81
    longitudinal accel = Xu * u + Xa1s * a1s
    vertical accel = Zcol * (_coll_in - hover coll) - 9.81 + Zw * w

    b1s_dot = - p - b1s / tf +  (Lfa1s * a1s + Lflt * roll_in + Lflg * pitch_in) / tf
    a1s_dot = - q - a1s / tf + (Mfb1s * b1s + Mflt * roll_in + Mflg * pitch_in) / tf

## Multirotor example: 3DR X8-M
Run the commands below from the `ArduCopter` directory. The example model and
parameter files are in `Tools/autotest/models`.

```sh
sim_vehicle.py -f statespace-multi:../Tools/autotest/models/3DR_X8-M.json \
    --console --map \
    --add-param-file=../Tools/autotest/models/3DR_X8-M.parm
```

The model uses the plus motor configuration (`FRAME_CLASS=1`,
`FRAME_TYPE=0`). Its parameter file sets `MOT_THST_EXPO=0`,
`MOT_SPIN_MIN=0`, `MOT_SPIN_ARM=0`, `MOT_SPIN_MAX=1`, and
`MOT_YAW_HEADROOM=0` so the motor mixer passes the control inputs through
without the usual thrust shaping or yaw headroom adjustment. The four motor
outputs are combined to recover normalized roll, pitch, and yaw commands
(from -1 to 1) and throttle (from 0 to 1). The file's
`MOT_THST_HOVER=0.39` matches the model's `thr_hover` value.

The JSON model provides the stability and control derivatives, including
`Xu`, `Yv`, `Zw`, `Lv`, `Mu`, `Nr`, `Xlon`, `Ylat`, `Zcol`, `Llat`, `Mlon`,
and `Nped`, plus the motor response terms `Lag` and `Lead`. Its equations
include lagged control inputs:

```text
roll accel         = Lv*v + Lp*p + Llat*Dlatlag
pitch accel        = Mu*u + Mq*q + Mlon*Dlonlag
yaw accel          = Nr*r + (Nped - Lag*Lead)*Dpedlag + Lag*Lead*yaw_in
lateral accel      = Yv*v + Ylat*Dlatlag
longitudinal accel = Xu*u + Xlon*Dlonlag
vertical accel     = Zcol*(Dcollag - thr_hover) - g + Zw*w
```

Here `u`, `v`, and `w` are body-frame velocities; `p`, `q`, and `r` are
body-frame angular rates. `Lag` controls the response of the lagged roll,
pitch, throttle, and yaw inputs, while `Lead` affects the yaw response.

## Helicopter example: Blade 360
Run the commands below from the `ArduCopter` directory. The example model and
parameter files are in `Tools/autotest/models`.

```sh
sim_vehicle.py -f statespace-heli:../Tools/autotest/models/blade360.json \
    --console --map \
    --add-param-file=../Tools/autotest/models/blade360.parm
```

The parameter file selects a simple H1 swashplate
(`H_SW_TYPE=1`) and sets `H_CYC_MAX=4500`. This lets the state-space model
reconstruct the roll and pitch cyclic inputs, collective, and yaw from the
motor-class outputs. The state-space model supplies the rotor and vehicle
dynamics rather than relying on the motors library's propulsion model.

Helicopter models can use direct control derivatives or include rotor
flapping states. The flapping model uses `a1s` and `b1s` for longitudinal and
lateral rotor flapping, with `tf` as the rotor flapping time constant.
`tf` must be positive; if it is unknown, 0.05 seconds is a reasonable
estimate. The Blade 360 JSON includes the helicopter-specific derivatives
`Xa1s`, `Yb1s`, `Ma1s`, `Lb1s`, `Lfa1s`, `Mfb1s`, `Lflt`, `Lflg`, `Mflt`,
and `Mflg`, as well as rotor and collective parameters.

## Model files

Each model JSON file contains floating-point parameters named after the
derivatives used by the equations. Parameters not present in a file retain
their default value. The state-space model uses body-frame velocities and
angular rates, applies any configured roll/pitch, pedal, or collective
delays, then integrates the resulting accelerations.
