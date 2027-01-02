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

---

## Lesson 4. Finding height

Id: finding-height
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

Needs: lesson 1

### 4a. How does PX4 settle on one height?

1. Several sensors can tell height, and each measures something else. A barometer measures air pressure, a satellite receiver its position, a range finder the distance to the ground below, and a camera system the position relative to what it sees.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "A source of height data - GPS, barometric pressure, range finder, external vision or a combination of those"
   - general, for what each one measures
2. So they never agree exactly. PX4 can use several at once, but one of them has the last word: over the long term, the height follows the one chosen as reference.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Over the long term the height estimate follows the "reference source" of height data."
3. Without a reference, two sensors that slowly move apart would pull the estimate back and forth between them.
   - general
4. The barometer does move slowly. When the weather changes, or the sensor warms up, its reading changes although the vehicle stays at the same height.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "A barometer at a constant altitude is subject to drift in its measurements due to changes in the ambient pressure environment or variations of the sensor temperature."
5. Near sea level, one hectopascal of pressure is worth about eight metres of height. So if the weather lowers the pressure by one hectopascal, a parked vehicle seems to have climbed about eight metres.
   - general, arithmetic
6. PX4 corrects this by estimating how far the barometer is off. It compares it with the satellite height, which does not drift with the weather.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "EKF2 estimates the bias using GNSS height (if available) a "non drifting" reference."
7. Satellite height alone would not do either. It is inaccurate in many places, above all between buildings that reflect the signal. So the barometer shows the quick changes, and the satellites reveal the slow drift.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "GPS is inaccurate in many environments, and particularly in urban environments where you have signal reflections off buildings."
   - general, for the division of work

### 4b. Why can a drone refuse to land?

1. Close to the ground, the air that the propellers push down hits the ground and makes a zone of high pressure below the vehicle.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "This is caused when air pushed down by the propellers hits the ground and creates a high pressure zone below the drone."
2. The barometer measures this higher pressure, and higher pressure is read as lower height. During a landing the reported height can dip by about six metres.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "one can read a barometer dip of about 6 meters during landing"
3. So the autopilot believes that the vehicle is lower than it really is, and commands a climb that nobody asked for. The pilot sees the vehicle climb back into the air just above the ground.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The result is a lower reading of pressure altitude, leading to an unwanted climb being commanded."
4. The repair is to tell the filter how large this dip is. Near the ground it then ignores dips up to that size. The size is read from the height plot of an earlier flight, and a margin of ten percent is added, so six metres become 6.6.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "in this case a value of 6.6 meters would be a good starting point"
   - code `src/modules/ekf2/EKF/aid_sources/barometer/baro_height_control.cpp`: "applying a temporary deadzone to baro innovations"
5. The correction must only work near the ground. If the vehicle can measure its height above the terrain, for example with a range finder, a height limit decides when the correction is active.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "the above ground-level altitude below which ground effect compensation should be activated"
6. Without such a measurement that limit has no effect, and PX4 uses rules of thumb to decide whether the vehicle is near the ground.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "If no terrain estimate is available this parameter will have no effect and the system will use heuristics"

### 4c. Why can a drone sink each time it stops?

1. The barometer sits inside the hull. When the vehicle moves, air flows over the hull and changes the pressure inside. Where the holes and leaks are decides whether that pressure goes up or down, similar to a wing.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "Depending on the location of holes/leaks in the hull, you can end up with under or overpressure (similar to a wing)."
2. Take a vehicle whose hull pressure goes up while it moves. The barometer now reports a height that is too low, although the real height has not changed.
   - general, follows from step 1
3. When this vehicle stops, the extra pressure is gone. The reported height goes up, although the vehicle did not climb.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "when the vehicle stops moving the static pressure drops, the sensor reports a higher altitude, and the vehicle compensates by descending"
4. In a mode that holds height, the autopilot believes that the vehicle is now too high, so it descends. The pilot sees the vehicle lose height each time it stops.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "This might manifest as the vehicle losing altitude when it stops moving"
5. Only changes of airspeed show the error. A fixed wing vehicle keeps a more constant airspeed, so the problem is most visible on multicopters, which stop and start.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "The problem is particularly visible on multicopters because fixed wing vehicles move with a more constant airspeed"
6. The first repair is in the hull: venting holes filled with foam make the pressure change smaller. Only what remains is corrected in software.
   - docs `docs/en/advanced_config/static_pressure_buildup.md`: "One solution is to use foam-filled venting holes to reduce the buildup (as much as possible) and then attempt dynamic calibration to remove any remaining effects."
7. The software correction calculates how much pressure the wind on the hull adds or removes, and takes it out before pressure is turned into height. So it only works while PX4 also estimates the wind.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "provided wind speed state estimation is active"

---

## Lesson 5. Finding north

Id: finding-north
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

Needs: lessons 1 and 2

### 5a. Why is heading harder to measure than tilt?

1. Tilt has a natural reference: gravity always pulls down. Heading has none. Turn a level vehicle on the spot, and gravity feels exactly the same.
   - general
2. The gyro measures the turning, but its bias makes the calculated heading drift. Something else has to hold it.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "constrain the heading drift (caused by gyro bias)"
3. The usual answer is a compass, called a magnetometer. It measures the magnetic field of the Earth, which points roughly north.
   - general
4. That field is weak. Strong currents in the wires to the motors make magnetic fields of their own, and steel nearby bends the field. Then the compass points the wrong way, and nothing in its reading says so.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "high current close to the sensor, external anomalies"
   - general, for the mechanism
5. Magnetised parts of the vehicle add a fixed error. PX4 can only separate it from the field of the Earth while the vehicle turns, because then the Earth's field moves past the sensor, and the error turns along with it.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "are only observable while the drone is rotating"
   - general, for the reason
6. Close to the magnetic poles the field points steeply into the ground. Little of it is left in the horizontal direction, which is the part that shows north.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "the earth's magnetic field has a high inclination"
   - general, for the reason
7. A wrong heading is dangerous for holding position. The vehicle wants to go back north, but what it takes for north is another direction. Each correction pushes it somewhere else, and it can begin to fly in growing circles.
   - general

### 5b. How can movement reveal the heading?

1. Imagine a vehicle that speeds up. Its accelerometer says: I am being pushed forward, toward my nose. It does not know in which compass direction that is.
   - general
2. The satellite receiver says: we are getting faster toward the east. It does not know where the nose points.
   - general
3. Put together, they give the answer. If forward for the vehicle is east on the map, the nose points east.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The true heading is observable when the vehicle is accelerating (linear acceleration) while absolute position or velocity measurements are fused (e.g. GPS)."
4. This only works while the speed changes. A vehicle that hovers calmly reveals nothing about its heading.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "the heading can only be initialized after sufficient horizontal acceleration"
5. PX4 uses this idea as a safety net. Beside the main filter it runs five small ones, each following its own idea of the heading. They use motion and satellite speed, and never look at the compass.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "do not rely on any prior knowledge of the yaw angle or magnetometer measurements"
   - code `src/modules/ekf2/EKF/yaw_estimator/EKFGSF_yaw.h`: "N_MODELS_EKFGSF = 5"
6. Their answers are combined into one heading, and each small filter gets its own weight in it. The ones that fit the measurements better count more.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "These individual yaw angle estimates are then combined using a Gaussian Sum Filter (GSF)."
   - general, for what decides the weight
7. If navigation fails after takeoff in a way that points to a bad compass, the main filter resets its heading to this backup, and stops using the compass.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "is used to reset the yaw for the main 24-state EKF when a post-takeoff loss of navigation indicates that the yaw estimate from the magnetometer is bad"

### 5c. How much should the compass be allowed to change?

1. By default the compass only corrects the heading before the vehicle is armed. After arming it corrects the whole attitude, tilt included.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "The magnetometer readings only affect the heading estimate before arming, and the whole attitude after arming."
2. That helps against tilt errors, but it has a price: a disturbed compass can now make the tilt worse as well.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Incorrect magnetic field measurements can degrade the tilt estimate."
3. You can allow it to correct the heading only. Then a bad compass never touches the tilt. But if the vehicle flies without position or speed measurements, tilt errors are no longer corrected by the compass.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Tilt errors that could arise when flying without velocity/position aiding are not corrected when using this method."
4. If the compass is fine on the ground, but disturbed as soon as the motors draw current, PX4 can use it just once, to find the starting heading.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "This is useful when the data can be used before arming but not afterwards"
5. It also works with no compass at all. But then PX4 does not know the heading at takeoff. The vehicle must first move some distance horizontally before it can use satellite positions.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "provided some horizontal movement after takeoff can be performed to enable the yaw to become observable"
6. Two satellite antennas avoid the problem. The direction from one antenna to the other gives the heading, also while standing still, and no magnetic field can disturb it.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "can be used to provide a heading measurement that replaces the use of magnetometer data"
   - general, for how it works

---

## Lesson 6. The control cascade

Id: control-cascade
Part: Control
Page: flight_stack/controller_diagrams

### 6a. Why does a multicopter need several controllers in a row?

1. A multicopter cannot push itself sideways. Its propellers only push along its own upward direction. To move to the right, it has to tilt to the right first.
   - general
2. So the wish to be somewhere else is translated step by step: from position to speed, from speed to acceleration, from acceleration to tilt, from tilt to turning, and from turning to the motors. Such a chain of controllers is called a cascade.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "This is a standard cascaded control architecture."
   - general, for the list
3. The outermost controller is simple. The farther the vehicle is from its target, the more speed it asks for.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Simple P controller that commands a velocity."
4. The next one compares that speed with the real speed, and asks for an acceleration. The acceleration is then turned into a tilt and an amount of thrust.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "PID controller to stabilise velocity. Commands an acceleration."
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The acceleration setpoints generated by the velocity controller will be converted to thrust and attitude setpoints."
5. The attitude controller compares the wanted tilt with the real one, and asks for a turning speed. The innermost controller, the rate controller, makes the vehicle turn at that speed.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "This controls the orientation and outputs desired body rates"
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "The rate controller is the inner-most loop"
6. Each controller trusts that the one inside it does its job promptly. So the inner ones must be faster than the outer ones.
   - general
7. That is why a multicopter is tuned from the inside out. If the rate controller is bad, it shows in every flight mode, even as twitches while the vehicle should hold still.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "A well-tuned rate controller is very important as it affects _all_ flight modes."
   - general, for the order of tuning
8. The pilot can enter the chain at different places. In acro mode the sticks ask for a turning speed, in stabilized mode for a tilt. The controllers farther out are simply left out.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Depending on the mode, the outer (position) loop is bypassed"
   - general, for the two modes

### 6b. What do the three parts of the rate controller do?

1. The first part is proportional, called P. It pushes against the error, and twice the error gives twice the push. It makes the response quick, so it should be as high as possible without causing oscillations.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "It is responsible for a quick response and thus should be set as high as possible, but without introducing oscillations."
2. Why not higher? The vehicle needs a moment to react. If the push is too strong, it has gone too far by the time the correction ends, and the next push goes the other way. You see fast oscillations.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "you will see high-frequency oscillations"
   - general, for the reason
3. The second part is the derivative, called D. It looks at how quickly the turning speed changes, and brakes it. That prevents overshooting.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "It is required but should be set only as high as needed to avoid overshoots."
4. But quick changes are also what noise looks like. So D makes noise larger, and too much of it makes the motors twitchy and hot.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "term amplifies noise"
5. P and D leave one thing undone. If the battery sits off centre, it takes a constant push to stay level, and P only pushes while there is an error. So a small error would remain.
   - general
6. The third part, the integral or I, remembers. As long as an error remains, it adds more push, until the error is gone.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "keeps a memory of the error"
7. Too much I makes slow oscillations. The remembered push is still there when the error is already gone, and it takes time to take it back.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "you will see slow oscillations"
   - general, for the reason

### 6c. What happens when the motors have no more to give?

1. Controllers can ask for anything, but motors have a limit. At full thrust, something has to give way.
   - general
2. PX4 puts height first. It works out the thrust it needs to hold height, and mostly only what is left may be used to push sideways. A small reserve for sideways is kept, so that the vehicle never loses all control over where it drifts.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Compute required vertical thrust"
   - code `src/modules/mc_pos_control/PositionControl/PositionControl.cpp`: "Prioritize vertical control while keeping a horizontal margin"
3. An example with invented numbers. If holding height takes 80 percent of full thrust, 60 percent is left for sideways. That is more than 20, because the two directions are at a right angle and add up like the sides of a triangle.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "(MPC_THR_MAX^2 - thrust_z^2)^0.5"
   - general, arithmetic
4. So in a strong wind, a vehicle near its limit first gives up its place, and drifts with the wind. Only when even the reserve is needed does it also give up height.
   - general, follows from step 2
5. The limit has a second effect, on the part that remembers. While the motors are at full thrust, the error stays, so the memory keeps growing, although more push is impossible. This is called windup.
   - general
6. When the vehicle finally gets there, that stored push has to be worked off first, and the vehicle shoots past its target.
   - general
7. Therefore PX4 limits how much the memory can store. And when the motors cannot turn the vehicle any harder in one direction, the memory stops growing in that direction.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The integral authority is limited to prevent wind up."
   - code `src/lib/rate_control/rate_control.cpp`: "prevent further positive control saturation"
8. The outermost controller is limited as well. A target that is ten times farther away does not make the vehicle ten times faster, because the speed it may ask for has a maximum.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The commanded velocity is saturated to keep the velocity in certain limits."

---

## Lesson 7. Filters and delay

Id: filters-and-delay
Part: Control
Page: config_mc/filter_tuning

Needs: lesson 6

### 7a. Why does a single millisecond matter?

1. Something disturbs the vehicle, such as a gust. The time until the motors react to it is called the control latency.
   - docs `docs/en/config_mc/filter_tuning.md`: "is the delay from a physical disturbance of the vehicle until the motors react to the change"
2. A late correction answers a movement that is already over. At worst it pushes in the direction in which the vehicle is already swinging back, and makes the swing larger.
   - general
3. The more delay there is, the more gently the controller has to correct. With less delay, the proportional part can be set higher, and the vehicle flies better.
   - docs `docs/en/config_mc/filter_tuning.md`: "gains, which results in better flight performance"
4. The effect is large. Even one millisecond can make a clear difference.
   - docs `docs/en/config_mc/filter_tuning.md`: "Even one millisecond difference in the latency can have a significant impact."
5. Some of the delay is in the hardware. A soft frame, or a soft mount under the autopilot, passes movements on late.
   - docs `docs/en/config_mc/filter_tuning.md`: "A soft airframe or soft vibration mounting increases latency (they act as a filter)."
6. Some is in the wiring. On a Pixhawk, the main outputs go through an extra chip that adds more than five milliseconds. Motors on the auxiliary outputs avoid it.
   - docs `docs/en/config_mc/filter_tuning.md`: "To avoid the IO delay attach the motors to the AUX pins instead."
7. And some is there on purpose: the filters that remove noise from the gyro.
   - docs `docs/en/config_mc/filter_tuning.md`: "trade off increased latency for improved noise filtering"

### 7b. Why filter at all, if filters cost time?

1. A gyro does not only feel the turning of the vehicle. It also feels the shaking from motors and propellers.
   - general
2. The controller cannot tell them apart. It answers the shaking as if it were a real movement, and the D part makes it even larger.
   - docs `docs/en/config_mc/pid_tuning_guide_multicopter.md`: "term amplifies noise"
   - general
3. So the motors change speed all the time. They get hot, sometimes hot enough to be damaged. The flight time gets shorter, and the vehicle twitches.
   - docs `docs/en/config_mc/filter_tuning.md`: "Motors and ESCs can get hot, to the point where they get damaged."
   - docs `docs/en/config_mc/filter_tuning.md`: "Reduced flight time because the motors continuously change their speed."
4. A low-pass filter helps, because shaking is faster than flying. It lets slow changes through and holds fast ones back. The border between them is called the cutoff frequency.
   - general
5. A lower cutoff means less noise but more delay. A higher cutoff means less delay but more noise reaches the motors. There is no setting without a price.
   - docs `docs/en/config_mc/filter_tuning.md`: "To reduce the control latency, we want to increase the cutoff frequency for the low-pass filters."
   - docs `docs/en/config_mc/filter_tuning.md`: "will also increase the noise of the signal that is fed to the motors"
6. Not every part of the controller needs the same compromise. The D part suffers most from noise, and is hurt least by a little delay. So it gets a second low-pass filter of its own.
   - docs `docs/en/config_mc/filter_tuning.md`: "The D-term is most susceptible to noise while slightly increased latency does not negatively affect performance."

### 7c. How can a notch filter soften the compromise?

1. Shaking is often not spread out evenly. Much of it sits at a few frequencies, for example the rate at which the propeller blades pass by.
   - docs `docs/en/config_mc/filter_tuning.md`: "harmonics at the rotor blade pass frequency"
2. A notch filter cuts out just one narrow band and leaves the rest nearly untouched.
   - docs `docs/en/config_mc/filter_tuning.md`: "used to filter out narrow band noise"
3. Without it, the low-pass filter would have to start much lower to catch that noise, and would delay everything.
   - docs `docs/en/config_mc/filter_tuning.md`: "Without the notch filter you'd have to set the low pass filter cutoff much lower (increasing the phase lag)"
4. A fixed notch is right for a frame that always rings at the same frequency.
   - docs `docs/en/config_mc/filter_tuning.md`: "for example a bending mode of the airframe"
5. The shaking of the motors does not stay in place. It gets faster when the motors do. So PX4 can also move the notch along, using the speed that each motor controller reports.
   - docs `docs/en/config_mc/filter_tuning.md`: "The ESC RPM feedback is used to track the rotation frequency of each motor and its harmonics"
6. For example, a motor at 6000 turns per minute makes 100 turns per second. With two blades, a blade passes 200 times per second, so that is where the notch has to sit.
   - docs `docs/en/config_mc/filter_tuning.md`: "The blade pass frequency is the Nth harmonic for an N-blade propeller"
   - general, arithmetic
7. It follows that the reported speed has to be right. If it is wrong, the notch cuts in the wrong place, and the shaking goes through.
   - docs `docs/en/config_mc/filter_tuning.md`: "Before enabling, make sure that the ESC RPM is correct."
   - general, for the consequence
8. PX4 runs the notch filters first and the low-pass filter last. With the worst peaks already gone, the low-pass filter can keep a high cutoff, and the delay stays short.
   - docs `docs/en/config_mc/filter_tuning.md`: "The software gyro filters run in this order: ESC RPM notch filters, FFT notch filters, static notch filters, low-pass filter."
   - general, for the conclusion

---

## Lesson 8. Trading speed for height

Id: trading-speed-for-height
Part: Control
Page: flight_stack/controller_diagrams

### 8a. Why are speed and height so hard to control separately?

1. In an aeroplane it seems natural to let the throttle control the speed, and the nose control the height.
   - general
2. But raise the nose, and the plane climbs and also gets slower.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Increasing aircraft pitch angle will cause an increase in height but also a decrease in airspeed."
3. And add throttle, and the plane gets faster, and also climbs, because faster air over the wing gives more lift.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Increasing the throttle will increase airspeed but also height will increase due to the increase in lift."
4. So there are two controls, and each of them changes both things.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "which both affect the two outputs (airspeed and altitude) which makes the control problem challenging"
5. Two separate controllers would disturb each other. One raises the nose to climb, and the plane slows down. The other adds throttle to get the speed back, and the plane climbs too far. Now the first one lowers the nose, and it starts again.
   - general

### 8b. How does thinking in energy solve it?

1. Height is stored energy: a plane that is high can dive and get fast. Speed is energy as well: a plane that is fast can pull up and get high. Added together, they are the total energy.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The total energy of an aircraft is the sum of kinetic and potential energy."
2. An example, without counting drag. Slowing down from 20 to 15 metres per second pays for about nine metres of height.
   - general, arithmetic
3. The throttle changes the total. More thrust than drag makes it grow, and less thrust than drag lets it shrink.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Thrust (via throttle control) increases the total energy state of the aircraft."
   - general, for the role of drag
4. Raising or lowering the nose hardly changes the total. It moves energy from one store to the other. Nose up turns speed into height, and nose down turns height into speed.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "An increase in pitch angle transfers kinetic to potential energy and a negative pitch angle vice versa."
5. So PX4 gives each control one job. The throttle looks after the total, and the nose looks after the balance between height and speed. This method is called total energy control.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "We use thrust to regulate the specific total energy of the vehicle and pitch maintain a specific balance between potential (height) and kinetic (speed) energy."
6. Say the plane is too low and too fast. The total may be just right, so the nose goes up and the throttle can stay. If it is too low and too slow, energy is missing, and the throttle has to go up.
   - general, follows from step 5
7. All of this relies on the nose going where it is told. Poor control of height and speed often comes from poor control of the pitch angle, so that has to be tuned first.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "A poor tracking of airspeed and altitude is often caused by a poor tracking of the aircraft pitch angle."

### 8c. What does the plane give up when it cannot have both?

1. A setting decides how the nose weighs speed errors against height errors. By default both count the same.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "sets how the pitch loop weights speed errors against height errors in the energy balance"
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The default of 1 weights both equally."
2. At one end, the nose only cares about height. PX4 also does this when there is no airspeed sensor, because then it has no measured speed to care about.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "A value of 0 controls height only, which is also used when flying without an airspeed sensor."
3. At the other end, it only cares about speed. That is for gliders. They have no engine, so the only way to gain speed is to lower the nose and pay with height.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "Gliders, which have no throttle to accelerate with"
4. With an engine, the nose pays with height only up to the normal cruising speed. Going faster than that is the job of the throttle.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "accelerating beyond trim is the throttle's job"
5. So if you ask for more speed than full throttle can give, the plane does not dive to reach it. It holds its height and stays slower than you asked.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "the vehicle holds its altitude and settles at a lower airspeed than commanded"
6. Being too slow is different, because a wing that is too slow stops carrying the plane. Then PX4 shifts the weight toward speed by itself. The nose goes down, and height is spent to get the speed back.
   - docs `docs/en/flight_stack/controller_diagrams.md`: "The speed weight is also raised towards 2 automatically during underspeed recovery"
   - general, for the reason

---

## Lesson 9. Losing a motor

Id: losing-a-motor
Part: When things go wrong
Page: config/motor_failure_detection

### 9a. How does PX4 notice that a motor has failed?

1. Each motor has its own electronic speed controller, and a good one reports how much current the motor draws. PX4 knows what it told the motor to do, so it can calculate how much current that should take.
   - docs `docs/en/config/motor_failure_detection.md`: "The mechanism works by comparing the current each ESC reports against the current expected for the command that motor was given."
2. A motor that has lost its propeller has almost nothing to push against, so it draws less current than expected.
   - docs `docs/en/config/motor_failure_detection.md`: "Undercurrent means the motor drew less than expected, as a stalled or damaged one would."
   - general, for the lost propeller
3. The two never match exactly, not even in a healthy motor. So PX4 smooths the difference, and it only counts as a failure when it stays outside a band for some time.
   - docs `docs/en/config/motor_failure_detection.md`: "A trip happens when it leaves that band and stays out"
4. How wide should that band be? Current cannot fall below zero. If a motor should draw eight amperes in hover, a dead one can miss by eight at most.
   - docs `docs/en/config/motor_failure_detection.md`: "a rotor that stops producing thrust at hover throttle is a residual of at most 8 A"
5. In the other direction there is no such ceiling. When the throttle goes up quickly, a healthy motor draws much more than expected for a moment.
   - docs `docs/en/config/motor_failure_detection.md`: "The largest residuals seen in perfectly healthy flight are therefore positive, and there is no ceiling on them."
6. One band for both directions would have to be wider than those harmless peaks. It could end up wider than eight amperes, and a dead motor would never be noticed. So PX4 uses two bands, one for too little current and one for too much.
   - docs `docs/en/config/motor_failure_detection.md`: "Splitting the bands lets the undercurrent side sit where the faults are, while the overcurrent side stays above the transients."
7. All this takes time: about a second in practice for a complete loss. And it is switched off by default, because the limits have to be measured for each vehicle.
   - docs `docs/en/config/motor_failure_detection.md`: "Expect a few hundred milliseconds at best, and about a second in practice for a complete loss."
   - docs `docs/en/config/motor_failure_detection.md`: "Always calibrate on logs from the vehicle you are configuring"

### 9b. Why can six rotors fly on, when four cannot?

1. Every propeller drags on the air, and that twists the vehicle the other way. So half of the propellers turn one way and half the other, and the twists cancel.
   - general
2. If a vehicle with four rotors loses one, the twists no longer cancel, and it has no rotor to spare to fix that. It cannot hold its heading, and begins to spin. What remains is to land, or to end the flight.
   - docs `docs/en/config/motor_failure_detection.md`: "A quadrotor that loses a rotor cannot hold yaw, so the realistic responses there are landing or termination."
   - general, for the reason
3. Six rotors are more than the minimum. If PX4 is set up for it, it takes the dead motor out of its calculation, and spreads the work over the others.
   - docs `docs/en/config/motor_failure_detection.md`: "Vehicles with more rotors than the minimum can keep flying with one removed."
   - docs `docs/en/config/motor_failure_recovery.md`: "PX4 can reconfigure control allocation (mixing) in flight when a motor failure is detected"
4. The flight controllers do not have to know. They still ask for a turn or for thrust. Only the last stage, which shares this out to the motors, works with a different vehicle now.
   - docs `docs/en/concept/control_allocation.md`: "This ensures that the core controllers do not require special handling for each airframe geometry"
   - general, for the conclusion
5. One more motor matters: the one opposite the dead one. Its twist used to cancel the twist of the dead motor, and now nothing holds against it.
   - docs `docs/en/config/motor_failure_recovery.md`: "the rotor opposite the failed one is the rotor that used to cancel its drag (yaw) torque"
6. The simple answer is to stop that one too. The remaining four are symmetric again, but a third of the thrust is gone, and the heading can still drift.
   - docs `docs/en/config/motor_failure_recovery.md`: "leaving four symmetric rotors and no yaw bias to trim, but a third of the thrust is gone and the heading can still drift"
7. The other answer is to let it turn backwards when needed. Then it twists the vehicle the other way, and the heading can be held. But any motor can be the one that fails, so all six must be able to run in reverse.
   - docs `docs/en/config/motor_failure_recovery.md`: "Driving a rotor in reverse inverts both its thrust and its drag torque, so it can still generate yaw torque."
   - docs `docs/en/config/motor_failure_recovery.md`: "every motor on the vehicle has to be able to reverse (not just one of them)"
8. Either way the vehicle has less power in reserve. So fly gently, and land soon.
   - docs `docs/en/config/motor_failure_recovery.md`: "Fly gently and land as soon as it is safe to do so."

### 9c. Why does PX4 not change its mind during the flight?

1. Once PX4 has switched off the failed motor, it tells it to do nothing, and the motor draws nothing. Expected and measured current match again. The dead motor looks perfectly healthy.
   - docs `docs/en/config/motor_failure_detection.md`: "a motor that has been switched off would immediately look healthy again"
2. If PX4 believed that, it would use the motor again, and the vehicle would lose its balance again. Then it would detect the failure once more, and so on.
   - general
3. So the verdict stays until the vehicle is disarmed after the flight.
   - docs `docs/en/config/motor_failure_detection.md`: "The flag is held until the vehicle disarms."
4. That has a price. After a false alarm, a healthy motor stays marked as failed for the rest of the flight.
   - docs `docs/en/config/motor_failure_detection.md`: "so a fault that recovers stays flagged for the rest of the flight"
5. This is why the limits must fit the vehicle. Limits copied from another one either raise false alarms, or miss real failures.
   - docs `docs/en/config/motor_failure_detection.md`: "Values tuned for one vehicle will either false-trip or go blind on another"
6. A speed controller that goes silent is treated differently. If its reports come back, the motor is used again, because this time there is real news.
   - docs `docs/en/config/motor_failure_recovery.md`: "The ESC offline/fault check does clear if the ESC starts reporting again"
   - general, for the reason
7. One kind of failure stays invisible: a propeller that slips on its shaft. The motor draws the expected current, but makes no thrust.
   - docs `docs/en/config/motor_failure_detection.md`: "A motor that draws the expected current but produces no thrust, such as one with a slipping propeller adapter, is not detected."

---

## Lesson 10. Flying through GPS loss

Id: flying-through-gps-loss
Part: Knowing where you are
Page: advanced_config/gnss_degraded_or_denied_flight

Needs: lessons 1 and 3

### 10a. What is left when the satellites are gone?

1. Without satellites, the motion sensors carry on, but small errors grow quickly. With a tilt error of one degree, the calculated position is off by about two metres after five seconds, and by about three hundred after a minute.
   - general, arithmetic
2. So PX4 only trusts them alone for a short time. By default, after five seconds without any other help, it declares its horizontal position invalid.
   - code `src/modules/ekf2/module.yaml`: "before the EKF will report the horizontal nav solution as invalid"
3. A sensor that measures speed changes the picture. If the speed is wrong by a tenth of a metre per second, the position is off by only six metres after a minute.
   - general, arithmetic
4. On a multicopter that can be optical flow: a camera that looks down and watches how the ground moves past. It also needs to know how far away the ground is, because near ground seems to move faster than far ground.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "the vehicle must have an alternative source of position or velocity information, such as an Optical Flow sensor"
   - general, for how it works
5. A plane can use its airspeed. It measures how fast it moves through the air, assumes that it hardly slides sideways, and adds the wind that the filter has estimated. That gives the speed over the ground.
   - code `src/modules/ekf2/EKF/ekf_helper.cpp`: "no other aiding but air data"
   - general, for how it works
6. But once the satellites are gone, nothing shows that the wind has changed. If it changes by two metres per second, the position is off by 120 metres after a minute.
   - general, arithmetic
7. So a speed sensor slows the drift, but does not stop it. Navigating like this, from speed and time, is called dead reckoning.
   - general

### 10b. What does PX4 do when it no longer knows where it is?

1. PX4 does not only give up when the help stops. A hovering vehicle also loses its position when the filter becomes too unsure of it. By default it needs an accuracy of five metres to begin with, and once it has that, it may get two and a half times worse.
   - code `src/modules/commander/commander_params.yaml`: "factor of 2.5 applied (threshold for invalidation 2.5 times the one for validation)"
2. There are two limits for a reason. With only one, an estimate close to it would count as valid and invalid in turns.
   - general
3. If a pilot is flying in position mode, PX4 switches to altitude mode. It still holds the height, but the vehicle drifts with the wind, and the pilot has to correct that.
   - docs `docs/en/config/safety.md`: "will switch to [Altitude mode](../flight_modes_mc/altitude.md) if a height estimate is available"
   - general, for the drift
4. On a mission there may be no pilot. Then PX4 tries the best thing that is still possible. Returning home needs a position on the map. Landing in a controlled way needs at least a position relative to the start.
   - docs `docs/en/config/safety.md`: "(needs a valid global position and home position)"
   - docs `docs/en/config/safety.md`: "(needs a local position estimate)"
5. If a multicopter has neither, it descends. It stays level and comes down, but does not control where, so it drifts with the wind.
   - docs `docs/en/flight_modes_mc/descend.md`: "does not control its horizontal position, so it drifts with the wind"
6. A plane cannot stop and wait. So it first circles at the same height for a while, with its wings tilted by a fixed angle, and only then descends. That gives the satellites time to come back.
   - docs `docs/en/config/safety.md`: "circling with a constant roll angle"
   - general, for the reason
7. The pattern is always the same: each fallback needs to know less than the one before, and can do less.
   - general

### 10c. What happens when the satellites come back?

1. The signal is not used at once. It first has to pass the quality checks, and the estimate has drifted in the meantime. So the two now disagree about where the vehicle is.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "When GNSS is recovered it will be fused with other measurements when tests indicate it can be trusted."
2. In the automatic mode from lesson 3, the satellites win, unless another position source is in use. A small gap is closed gently. If the gap is too large for that, the estimate jumps to where they say the vehicle is.
   - code `src/modules/ekf2/EKF/aid_sources/gnss/gps_control.cpp`: "Start fusing the data without reset if possible to avoid disturbing the filter"
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "Vehicle will reset to GNSS measurements."
3. In the dead reckoning mode, the size of the gap decides, as long as another sensor helps. If the two are close enough, the satellites are used again. If they are too far apart, PX4 marks the satellite position as faulty.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "If estimated position/altitude is close enough to measurements, fusion resumes; if too far apart, data gets labeled as faulty."
4. Neither is right everywhere. After a short gap in open sky, you want the jump, because the satellites are right. Near a jammer or a false signal, you do not, because a deceived receiver can look perfectly healthy.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "Flying in open sky with reliable GNSS throughout the mission."
   - general, for the false signal
5. Even a true position can come as a jolt. If the estimate has drifted, the vehicle may move abruptly to correct it.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "This may cause jerky movements in position controlled modes if the estimate has drifted."
6. Dead reckoning also needs a beginning. The mode requires good satellites before takeoff, so it helps under a bridge or on the way into a building, but not in a flight that starts indoors.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "it is not suitable for pure-indoor use, as a GNSS signal is required before arming"
7. PX4's own guide calls this mode new, and says it has seen little testing in real flights. So try it first over an open field, where a pilot can take over.
   - docs `docs/en/advanced_config/gnss_degraded_or_denied_flight.md`: "This is a new feature with limited real-world testing."
   - general, for the advice

---

## Lesson 11. Several estimators at once

Id: several-estimators
Part: Knowing where you are
Page: advanced_config/tuning_the_ecl_ekf

Needs: lessons 2 and 3

### 11a. Which faults can a single filter not survive?

1. Many autopilots carry two or three sets of motion sensors. One set, a gyro and an accelerometer together, is called an IMU.
   - general
2. With a single filter, PX4 chooses one of them before the data reaches the filter.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "sensor selection and failover is performed before data is received by the EKF"
3. That helps when a sensor goes silent. It does not help when a sensor keeps talking, but tells the filter something badly wrong.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "does not protect against the sensor providing inaccurate data that exceeds the ability of the EKF and control loops to compensate"
4. The filter cannot see this from the inside. The motion sensors drive its prediction. If the prediction runs away, every other sensor seems to be wrong, as in lesson 3, and there is no second prediction to compare with.
   - general, follows from lessons 2 and 3
5. So PX4 can run several complete filters side by side, each with its own combination of sensors. Two IMUs and two compasses make four filters.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "could run with EKF2_MULTI_IMU = 2 and EKF2_MULTI_MAG = 2 for a total of 4 EKF instances"
6. Now a bad sensor only spoils the filters that use it. If one of the two IMUs fails, two filters go wrong, and the other two carry on.
   - general, follows from step 5
7. The price is computing power, and not every autopilot has enough to spare. So it depends on the board whether one filter runs or several.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "In practice this is limited by available computing resources."
   - code `boards/px4/fmu-v5x/init/rc.board_defaults`: "Single EKF: Skynode too loaded for the F7-default 3x Multi-EKF"

### 11b. How does PX4 find out which filter is right?

1. Nobody on board knows the truth. But each filter knows how well its predictions fit the other sensors. That is the test ratio from lesson 3: the smaller, the better the fit.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "By comparing the internal consistency of each EKF instance"
   - general
2. A small program, the selector, turns the ratios for speed, position and height into one score for each filter. A filter with a lower score is more believable.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "fmaxf(0.5f * (status.vel_test_ratio + status.pos_test_ratio), status.hgt_test_ratio)"
3. That takes time, though. A wrong turning speed first has to become a wrong tilt, and then a wrong speed, before the score shows it.
   - general
4. So PX4 also compares the motion sensors directly with each other. Small differences are normal. Only what goes beyond them is added up over time, until it is too much.
   - code `src/modules/sensors/SensorInconsistencyCusum.hpp`: "inconsistency above a deadband is integrated over"
5. With two sensors, a difference shows that one of them is wrong, but not which. Each is equally far from the other.
   - code `src/modules/sensors/SensorInconsistencyCusum.hpp`: "two sensors deviate equally from their mean, a third one is needed to tell which one is off"
6. With three, two still agree, and the odd one out is found. Every filter that uses it is declared unhealthy at once.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "if the gyro used by the EKF is faulty, declare the EKF unhealthy without delay"
7. With only two, the scores have to decide. PX4 then reacts to smaller differences between the filters than it usually would.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "without knowing which IMU is off, the innovations are all that is left to tell the instances apart"
   - code `src/modules/ekf2/EKF2Selector.cpp`: "unattributed_imu_fault ? 0.0f : fmaxf(_param_ekf2_sel_err_red.get(), 0.05f)"

### 11c. What happens during a switch, and what stays unprotected?

1. Only one filter is in charge at a time. Two healthy filters never agree exactly, so at a switch the position jumps by a little, although the vehicle did not move.
   - general
2. Without care, the vehicle would rush to make up for that jump. So the controller learns how large the jump was, and moves its target by the same amount. The vehicle stays where it is.
   - code `src/modules/mc_pos_control/MulticopterPositionControl.cpp`: "setpoint_to_adjust.position[0] += vehicle_local_position.delta_xy[0]"
3. Changing back and forth over small differences would be pointless. As long as the filter in charge is healthy, another one must be clearly better, and normally ten seconds must have passed since the last switch.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "if this instance has a significantly lower relative error to the active primary"
   - code `src/modules/ekf2/EKF2Selector.cpp`: "now > _last_instance_change + 10_s"
4. If the filter in charge is unhealthy, there is no such waiting. PX4 takes one that looks good, and prefers one that uses a different IMU.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "prefer candidates without a sustained warning, different IMU first"
5. Suppose the others look bad as well. Then PX4 holds on to the present one for up to five seconds, as long as it still reports, because the fault may pass, and a switch could make things worse.
   - code `src/modules/ekf2/EKF2Selector.cpp`: "ride out brief primary faults instead of switching to a diverged instance"
   - code `src/modules/ekf2/EKF2Selector.hpp`: "kWarnedFallbackDelay{5_s}"
6. What stays unprotected is everything the filters share. They all use the same satellite position. If it is false, it misleads all of them in the same way, and they agree with each other.
   - docs `docs/en/advanced_config/tuning_the_ecl_ekf.md`: "PX4 uses the data from one of them at a time"
   - general, for the consequence
7. Strong vibration is similar. It shakes all the motion sensors of an autopilot at the same time, so a second filter is no replacement for a good mount.
   - general
