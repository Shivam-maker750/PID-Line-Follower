#ifndef LINE_FOLLOWER_PID_H
#define LINE_FOLLOWER_PID_H

// Portable controller for eight digital line sensors, ordered left to right.
// Discrete PID gains from the original prototype (integral disabled).
class LineFollowerPID {
public:
    enum class State { Tracking, LineLost, StopBox, Stopped };
    struct Result { float position; int leftPWM; int rightPWM; State state; };

    LineFollowerPID(float kp=25, float ki=0, float kd=15,
                    int base=170, int max=255)
        : kp_(kp),ki_(ki),kd_(kd),base_(base),max_(max) { reset(); }

    void reset() { previous_=0; integral_=0; havePrevious_=false; latched_=false; }
    Result step(const int raw[8], int blackLevel=0) {
        if (latched_) return {0,0,0,State::Stopped};
        const int weights[8]={-4,-3,-2,-1,1,2,3,4};
        int sum=0,count=0;
        for(int i=0;i<8;++i) {
            if(raw[i]==blackLevel) { sum+=weights[i]; ++count; }
        }
        if(count==0) { latched_=true; return {0,0,0,State::LineLost}; }
        if(count==8) { latched_=true; return {0,0,0,State::StopBox}; }

        // Floating-point centroid avoids losing half-cell offsets.
        float error=float(sum)/float(count);
        float derivative=havePrevious_ ? error-previous_ : 0;
        if(ki_!=0) {
            integral_+=error;
            if(integral_>100) integral_=100;
            if(integral_<-100) integral_=-100;
        }
        float correction=kp_*error+ki_*integral_+kd_*derivative;
        previous_=error; havePrevious_=true;
        return {error, clamp(base_+correction),clamp(base_-correction),State::Tracking};
    }

private:
    int clamp(float speed) const {
        if(speed<0) return 0;
        if(speed>max_) return max_;
        return int(speed+0.5f);
    }
    float kp_,ki_,kd_;
    int base_,max_;
    float previous_,integral_;
    bool havePrevious_,latched_;
};
#endif
