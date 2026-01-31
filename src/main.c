#include <stdio.h>

typedef struct{
    double kp, ki, kd;
    double integral;
    double prev_error;
    double out_min, out_max;
}PID;

static double clamp(double x, double lo, double hi){
    if(x < lo) return lo;
    if(x > hi) return hi;
    return x;
}

static double pid_update(PID *pid, double setpoint, double measurement, double dt){
    double error = setpoint - measurement;
    pid->integral += error *dt;

    double integral_max=1000.0;
    pid->integral = clamp(pid->integral, -integral_max, integral_max);

    double derivative = (error-pid->prev_error)/dt;
    pid->prev_error = error;

    double out = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
    return clamp(out, pid->out_min, pid->out_max);
}

static double motor_step(double speed, double duty_percent, double dt){
    const double K=30.0;  //RPM per % duty
    const double tau=0.20;  //seconds
    double target = K * duty_percent;
    double speed_dot = (target-speed)/ tau;
    return speed + speed_dot*dt;
}

int main(void){
    const double dt=0.01;  //10ms
    const double sim_time=5.0; //seconds
    const int steps = (int)(sim_time/dt);

    PID pid ={
        .kp = 0.08, .ki = 0.25, .kd=0.0,
        .integral = 0.0, .prev_error=0.0,
        .out_min = 0.0, .out_max = 100.0
    };

    double speed = 0.0;
    double setpoint = 1200.0;
    double duty = 0.0;

    printf("t,setpoint_rpm,speed_rpm,duty_percent\n");

    for(int i=0; i<steps; ++i){
        double t=i*dt;

        if(t>2.5)
            setpoint = 800.0;

        duty = pid_update(&pid, setpoint, speed, dt);
        speed = motor_step(speed, duty, dt);

        printf("%.3f,%.1f,%.1f,%.2f\n", t, setpoint, speed, duty);
    }

    return 0;
}