#pragma once

#include<Arduino.h>
#include<math.h>

class CurrentController{
    private:
        float priv_kp;
        float priv_ki;

        float priv_integral = 0.0f;

        static constexpr float PWM_MAX = 255.0f;
        static constexpr float DEADZONE = 138.0f;

    public:
        CurrentController(
            float kp = 0.0f,
            float ki = 0.0f
        ):
        priv_kp(kp), priv_ki(ki){}
    
        void setGains(float newKP, float newKI){
            priv_kp = newKP;
            priv_ki = newKI;
        }

        void reset(){
            priv_integral = 0.0f;
        }

        int update(float reference, float measured, float dt) {

            if (!isfinite(reference) ||
                !isfinite(measured) ||
                !isfinite(dt)) {
                reset();
                return 0;
            }

            // tidak ada permintaan torsi
            if (reference <= 0.0 || dt <= 0.0f){
                reset();
                return 0;
            }

            measured = fabsf(measured);

            float error = reference - measured;

            float proportional = priv_kp*error;
            
            float candidateIntegral = priv_integral + priv_ki*error*dt;

            float candidateOutput = proportional + candidateIntegral;

            if(
                (candidateOutput >= 0.0f && candidateOutput <= PWM_MAX) ||
                (candidateOutput > PWM_MAX && error < 0.0f) ||
                (candidateOutput < 0.0f && error > 0.0f)
            ){
                priv_integral = candidateIntegral;
            }

            float output = proportional  + priv_integral;

            output = constrain(output, 0.0f, PWM_MAX);

            // kompensasi deadzone

            if(output <= 0.0f){
                return 0;
            }

            float compensatedPWM = DEADZONE + (output/PWM_MAX) * (PWM_MAX - DEADZONE);

            return (int)roundf(compensatedPWM);


        }
};