# Cause chains: how PX4 knows where it is

Each part answers one question. Its steps are told in order, one or more spoken paragraphs each.
The line under a step says where it comes from:

- **docs**: the PX4 documentation, with the sentence it rests on
- **code**: PX4's estimator source, at the commit in `recipe.toml`
- **general**: ordinary estimation theory or arithmetic that PX4 does not explain.

Sentences from `vision_target_estimator_advanced.md` describe another PX4 filter, the one for precision landing.
The mathematics is the same, but its settings are not EKF2's.

---

## Lesson 1. The Kalman filter

Id: kalman-filter
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

### 1a. Why is no single sensor enough?

1. A gyroscope measures how fast the vehicle turns, and an accelerometer measures how its speed changes. Neither measures tilt, speed or position directly. Those come from adding up many small readings over time.
   - docs `docs/en/sensor/gyroscope.md`: "PX4 uses a gyroscope for estimating the vehicle attitude (orientation)."
   - docs `docs/en/sensor/accelerometer.md`: "PX4 uses accelerometer data for velocity estimation."
2. Each reading is slightly wrong in two ways. Noise jumps around zero, so much of it cancels when added up. Bias is a small error that stays on the same side, so adding it up makes it grow.
   - general
3. Say a gyro has a bias of a tenth of a degree per second. After ten seconds the calculated tilt is wrong by one degree, although the vehicle did not turn.
   - general, arithmetic
4. An accelerometer at rest also feels the support against gravity. If the calculated tilt is one degree wrong, a little of that is mistaken for sideways acceleration: about 0.17 metres per second squared.
   - general, arithmetic
5. That false acceleration is added up into speed, and speed into position. If the tilt error stays at one degree, after ten seconds the calculated position is off by almost nine metres, and after a minute by about three hundred.
   - general, arithmetic
6. A satellite receiver has the opposite character. Each position is off by some amount, but the error does not keep growing with time. In exchange it reports less often, arrives late, and is jumpy from one reading to the next.
   - general
7. So the two kinds complete each other. The motion sensors are smooth and fast but drift. The position sensors are rough and slow but stay near the truth. A filter is the rule for combining them.
   - general

### 1b. How does the filter combine a guess with a measurement?

1. The filter keeps two things: its best estimate, and how unsure it is of that estimate. The second is called the variance. A larger variance means less sure.
   - general
2. First it predicts. It moves the estimate forward using the motion sensors. Because those are imperfect, each prediction makes the filter less sure, so the variance rises.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "Each predict step adds `spectral_density * dt` to the variance of the directly driven state."
3. Then a measurement arrives, and the filter compares it with what it predicted. The difference is called the innovation: the part of the measurement that is news.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The innovation, which is the difference between the state prediction and sensor observation is excessive."
4. The filter does not jump to the measurement. It moves only a fraction of the way. That fraction is the Kalman gain: the filter's own variance, divided by its variance plus the sensor's variance.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "The two interact through the Kalman gain $K \approx P / (P + R)$"
5. An example with invented numbers. The filter believes the height is 10 metres, with a variance of 1. The barometer says 12, with a variance of 9. The gain is one tenth, so the estimate moves from 10 to 10.2 metres.
   - general, arithmetic
6. Now let the filter be as unsure as the barometer, with a variance of 9 as well. The same reading has a gain of one half, and the estimate moves from 10 to 11 metres. The sensor did not change. Only the filter's confidence did.
   - general, arithmetic
7. After the correction the filter is surer than before, so its variance falls. Then the next prediction raises it again. The loop repeats: predict and become less sure, correct and become surer.
   - general

### 1c. What happens when the filter's confidence is set wrongly?

1. Two settings decide the gain. Process noise says how quickly the filter loses trust in its own prediction. Observation noise says how little a sensor is trusted.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "The **process noise** of the prediction model sets how much the prediction is trusted between updates."
2. If a sensor's noise is set higher, its gain falls, and it has less influence on the estimate.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "Larger reported variance means a smaller Kalman gain and less influence on the state."
3. If the process noise is set lower, the gain falls too, because the filter stays surer of its prediction. Each measurement moves the estimate less.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "A stiffer prediction (smaller process noise) shrinks the Kalman gain because the predicted covariance $P$ is smaller, so each observation moves the state less."
4. If the filter trusts its prediction far too little, the gain comes close to one. The estimate chases every sample, including its noise.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "the state chases every sample"
5. Push it too far the other way and the gain comes close to zero. The estimate is calm, but it reacts too little to corrections that are right.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "the filter under-reacts to legitimate corrections"
6. There is no setting that gives both. A smoother estimate is also a slower one.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "Each step toward a smoother state is also a step toward slower response to legitimate motion."
7. So the honest way to tune is to give each sensor the noise it really has, and not to use the numbers as volume knobs.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "It is therefore important to have a realistic $R$ from each sensor."

---

## Lesson 2. What EKF2 estimates

Id: what-ekf2-estimates
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

Needs: lesson 1

### 2a. What does PX4's filter keep track of, and what drives it?

1. PX4's navigation filter is called EKF2. The K and F are Kalman filter, and the E is for extended: it handles turning, which is not a straight-line calculation, by treating each small step as if it were straight.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "PX4's Navigation filter uses an Extended Kalman Filter (EKF) algorithm"
   - general, for the meaning of "extended"
2. It estimates attitude, velocity and position. It also estimates things nobody asked for: the bias of the gyro and the accelerometer, the magnetic field of the Earth and of the vehicle itself, the wind, and the height of the ground.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "IMU gyro bias estimates - X, Y, Z (rad/s)"
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Wind velocity - North, East \(m/s\)"
3. It needs those extras because they spoil the rest. Before each gyro reading is used, the estimated bias is taken off, so the drift from lesson 1 grows more slowly.
   - code `src/modules/ekf2/EKF/ekf.cpp`, `predictState`: "Vector3f corrected_delta_ang = imu_delayed.delta_ang - delta_ang_bias_scaled;"
4. The gyro and accelerometer have a special role. They only drive the prediction. The filter never treats them as a measurement to compare with.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "IMU data is not used as an observation in the EKF derivation."
5. Every other sensor corrects. Satellite position, air pressure, compass, airspeed and camera each pull the prediction back toward what they see.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Other sensor data can then be used to estimate additional states."
   - general, for the wording of the two roles
6. To start at all, the filter needs three things: the motion sensors, something that gives heading, and something that gives height. With only those it knows its tilt, its heading, its height and its climb rate, but not where it is on the map.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "This mode requires IMU data, a source of yaw (magnetometer or external vision) and a source of height data."

### 2b. How can a position sensor correct the tilt?

1. Nothing on board measures the gyro bias directly while flying. Yet EKF2 finds it, using sensors that only see position and speed.
   - general
2. It works because errors are linked. If the calculated tilt is wrong, the calculated speed starts to drift in a matching direction, as in lesson 1.
   - general
3. The filter keeps track of these links. Besides a variance for each value, it stores how the error in one value goes together with the error in another. That is the covariance.
   - general
4. So when a satellite receiver reports a different speed than predicted, the filter asks what could have caused it. Part of the answer is speed, part is tilt, and part is sensor bias.
   - general
5. One difference therefore corrects everything linked to it at once: attitude, velocity, position and both biases, each by its own share.
   - code `src/modules/ekf2/EKF/ekf_helper.cpp`, `computeKalmanGain`: "// K = P * H / innov_var"
   - code `src/modules/ekf2/EKF/ekf_helper.cpp`, `fuse`: "_state.gyro_bias = matrix::constrain(_state.gyro_bias - K.slice<State::gyro_bias.dof, 1>(State::gyro_bias.idx,"
6. That is why PX4 estimates all of this in one filter. Attitude gains from every sensor, also from those that never measure attitude.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "means that attitude estimation benefits from all sensor measurements"
7. The same link can do harm. If a wrong measurement is accepted, it does not only move the position. It can also bend the tilt and the bias.
   - general, follows from step 5

### 2c. Why does the filter work in the past?

1. Sensors report late, and not equally late. By the time a satellite position arrives, the vehicle has already moved on.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The EKF runs on a delayed 'fusion time horizon' to allow for different time delays on each measurement relative to the IMU."
2. Comparing an old position with the present prediction would show a difference even if both were right. The filter would then correct an error that does not exist.
   - general
3. So EKF2 runs slightly in the past. Every sensor's data waits in a buffer, and is used when the filter reaches the moment it was measured.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Data for each sensor is FIFO buffered and retrieved from the buffer by the EKF to be used at the correct time."
4. But the controllers need to know where the vehicle is now. So a second, simpler filter takes the delayed estimate and carries it forward to the present with the stored motion data.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "A complementary filter is used to propagate the states forward from the 'fusion time horizon' to current time using the buffered IMU data."
5. The delay must be at least as long as that of the slowest sensor, or its data would arrive too late to be used at the right moment.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "This value should be at least as large as the longest delay"
   - general, for the reason
6. A longer delay than needed has a price: a longer stretch is bridged by motion sensors alone, so the present estimate gets less accurate.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Reducing the 'fusion time horizon' delay reduces errors in the complementary filter used to propagate states forward to current time."

---

## Lesson 3. When to trust a sensor

Id: when-to-trust-a-sensor
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

Needs: lessons 1 and 2

### 3a. How does EKF2 decide to ignore a measurement?

1. Some measurements are not just noisy but wrong, for example when a satellite signal bounces off a building. Even a small gain would let them pull the estimate away.
   - general
2. So before using a measurement, EKF2 looks at the innovation: how far is it from the prediction? Every sensor goes through such a check.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "All observations have a statistical confidence checks applied to the innovations."
3. What counts as too far is not a fixed distance. It depends on how unsure the filter is and how noisy the sensor is, added together. If both are sure, a small difference is already suspicious.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "the error between measurement and current state as well as the estimated variance of the state and the variance of the measurement itself"
4. The limit is a number of standard deviations, called the gate. For the barometer the default is five.
   - docs `docs/en/advanced_config/parameter_reference.md`: "Sets the number of standard deviations used by the innovation consistency test."
5. An example: with the default barometer noise of 3.5 metres, and a filter that is sure of its height to about one metre, the barometer must disagree by about 18 metres before it is ignored. The gate stops gross errors, not small ones.
   - docs `docs/en/advanced_config/parameter_reference.md`: "Measurement noise for barometric altitude."
   - general, arithmetic
6. PX4 logs this as a test ratio. Below one, the measurement is used. Above one, it is rejected.
   - code `src/modules/ekf2/EKF/ekf_helper.cpp`, `updateAidSourceStatus`: "const float test_ratio = sq(innovation) / (sq(innovation_gate) * innovation_variance);"
7. So a sensor that drifts away slowly is hard to catch. The estimate follows it a little each time, and the difference may never get large enough to fail the check.
   - general

### 3b. What if the sensor is right and the filter is wrong?

1. The check only says that the two disagree. It cannot say which one is wrong.
   - general
2. Strong vibration is the classic case. It disturbs the accelerometer, so the predicted height runs away. The barometer is right, but it now looks wrong, and it is rejected.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "An example of this is excessive vibration causing a large vertical position error, resulting in the barometer height measurement being rejected."
3. A distance sensor can be rejected while it works perfectly. Fly up a slope at a constant height above it: the sensor sees no change, while the accelerometer says the vehicle climbs. The sensor is right. The assumption that the ground is flat is wrong.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "because the rangefinder altitude does not change while that estimated from the accelerometer does"
4. Settings can cause it too. If a sensor claims to be more accurate than it is, the gate becomes too narrow, and healthy data is thrown away.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "If $R$ is under-reported, even small innovations exceed the gate and healthy data is rejected."
5. If it claims to be less accurate than it is, the gate becomes too wide, and bad samples get through.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "If $R$ is over-reported, even corrupted samples pass the gate and pollute the state."
6. So when a sensor is rejected again and again, do not widen the gate first. Ask whether its noise setting is honest, and whether vibration is spoiling the prediction.
   - docs `docs/en/advanced_features/vision_target_estimator_advanced.md`: "the first fix is the noise floor, not the threshold"
   - general, for the advice about vibration

### 3c. What happens when a sensor stays rejected?

1. While a sensor is rejected, and nothing else measures the same thing, the filter lives on prediction alone. The estimate drifts, and its variance rises.
   - general, follows from 1b
2. A rising variance also widens the gate. So a healthy sensor can be accepted again by itself, once the filter admits it is unsure enough.
   - general, follows from 3a
3. If that does not happen, the filter does not wait forever. When all height sources have failed for five seconds, it stops correcting gently and resets its height to the sensor it uses as reference.
   - code `src/modules/ekf2/EKF/common.h`: "const unsigned hgt_fusion_timeout_max{5'000'000};"
   - code `src/modules/ekf2/EKF/aid_sources/barometer/baro_height_control.cpp`: "// All height sources are failing"
4. If another height sensor still agrees with the filter, the outcome is reversed. The barometer is the odd one out, so it is marked as faulty and the height continues without it.
   - code `src/modules/ekf2/EKF/aid_sources/barometer/baro_height_control.cpp`: "// Some other height source is still working"
5. For satellite position you choose the behaviour. The automatic mode assumes the signal is usually right, so after a long disagreement it resets to it, if no other position source is in use.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "EKF2 resets on fusion timeouts if no other source of position is available."
6. The other mode, dead reckoning, assumes the signal may be lost or false for a long time. It avoids the reset as long as another source of position or speed is in use, such as airspeed or optical flow.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Assumes that GNSS might be lost indefinitely, so resets should be avoided while we have other estimates of position data."
7. Each choice fails in its own way. The automatic mode can jump to a false position. The cautious mode can refuse a true one, if the estimate has drifted too far from it.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Vehicle will reset to faulty position - potentially dangerous."
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "if too far apart, data gets labeled as faulty"
8. And one case cannot be caught at all. If the satellite position is already false at power-up, there is nothing to compare it with. Then only a person looking at the map can notice.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The system cannot automatically detect faulty GNSS data during vehicle boot as no baseline comparison exists."
