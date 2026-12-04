pid_t roll_r  = {KP_R, KI_R, KD_R, 0, 0, 0.25f},
      pitch_r = {KP_R, KI_R, KD_R, 0, 0, 0.25f},
      yaw_r   = {KP_Y, KI_Y, 0,    0, 0, 0.25f};

void control_update(float dt, float thr,                       // thr: 0..1
                    float roll_sp, float pitch_sp, float yaw_rate_sp,   // from MAVLink
                    float roll, float pitch,                    // Kalman angles (deg)
                    float gx, float gy, float gz,               // gyro rates (deg/s)
                    float m[4])                                 // out: motors 0..1
{
    // outer loop (roll, pitch only)
    float roll_rate_sp  = angle_p(KP_ANGLE, roll_sp,  roll);
    float pitch_rate_sp = angle_p(KP_ANGLE, pitch_sp, pitch);

    // inner loop (all three)
    float r = pid_rate(&roll_r,  roll_rate_sp,  gx, dt, thr);
    float p = pid_rate(&pitch_r, pitch_rate_sp, gy, dt, thr);
    float y = pid_rate(&yaw_r,   yaw_rate_sp,   gz, dt, thr);

    // mixer: your board's labels. CHECK EVERY SIGN with props off.
    m[0] = thr + r + p - y;   // M1 front-left
    m[1] = thr - r + p + y;   // M2 front-right
    m[2] = thr + r - p + y;   // M3 back-left
    m[3] = thr - r - p - y;   // M4 back-right
    for (int i = 0; i < 4; i++) m[i] = clampf(m[i], 0.05f, 1.0f);   // keep a small idle
}