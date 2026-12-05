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
  EKF3 covariance prediction, nextP = F*P*F' + G*Q*G', computed for the
  structure of the state transition matrix F rather than as fully expanded
  equations
 */
#pragma once

#include <AP_Math/AP_Math.h>

// predict the 24-state covariance matrix P forward one IMU step into nextP
void EKF3_predict_covariance(const ftype *P, ftype *nextP, uint8_t stateIndexLim, bool quatCovResetOnly,
                             const QuaternionF &quat, const Vector3F &delAng, const Vector3F &delVel,
                             const Vector3F &delAngVar, const Vector3F &delVelVar, ftype dt);
