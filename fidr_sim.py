import matplotlib.pyplot as plt

# 1. SETUP
dt = 0.05               # Time step (0.05 seconds)
total_time = 10.0       # Run simulation for 10 seconds
target_angle = 20.0     # We want the F1 flap at 20 degrees
Kp = 1.5                # Controller strength (P-gain)

actual_angle = 0.0      # Real physical flap position
predicted_angle = 0.0   # Our math model's guess (Digital Twin)
fault_detected = False  # Starts healthy

# Lists to save data for the graph
times, actuals, sensors, residuals = [], [], [], []

# 2. SIMULATION LOOP (Runs 200 times)
for step in range(int(total_time / dt)):
    t = step * dt

    # Inject a fake sensor drift starting at t = 5 seconds
    drift = 2.0 * (t - 5.0) if t >= 5.0 else 0.0
    sensor_angle = actual_angle + drift

    # 3. FAULT DETECTION (Compare sensor vs. math model)
    residual = abs(sensor_angle - predicted_angle)
    if residual > 2.0:
        fault_detected = True

    # 4. RECOVERY (If broken, ignore sensor and trust the math model)
    feedback = predicted_angle if fault_detected else sensor_angle

    # PID Controller (P-only): move faster when far from target
    error = target_angle - feedback
    command_speed = Kp * error

    # Move the real flap and update our math model
    actual_angle += command_speed * dt
    predicted_angle += command_speed * dt

    # Save values for plotting
    times.append(t)
    actuals.append(actual_angle)
    sensors.append(sensor_angle)
    residuals.append(residual)

# 5. PLOT THE RESULTS
plt.plot(times, actuals, label="Actual Flap Angle", linewidth=2)
plt.plot(times, sensors, "--", label="Drifting Sensor")
plt.plot(times, residuals, ":", label="Residual (Error)")
plt.axhline(target_angle, color="green", linestyle="-.", label="Target (20°)")
plt.legend()
plt.xlabel("Time (seconds)")
plt.ylabel("Angle (degrees)")
plt.title("F1 Flap Sensor Drift & FDIR Recovery")
plt.grid(True)
plt.show()