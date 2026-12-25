#include "LineFollowerPID.h"
#include <cassert>
#include <cmath>
#include <iostream>
using State=LineFollowerPID::State;
void pattern(int mask,int raw[8],int black=0) {
    for(int i=0;i<8;++i)raw[i]=(mask&(1<<i))?black:1-black;
}
int main() {
    LineFollowerPID p;
    int raw[8];
    // Every possible input pattern for both sensor polarities.
    for(int black=0;black<=1;++black) {
        for(int mask=0;mask<256;++mask) {
            p.reset();pattern(mask,raw,black);auto r=p.step(raw,black);
            if(mask==0 || mask==255) {
                assert(r.leftPWM==0 && r.rightPWM==0);
                assert(r.state==(mask==0?State::LineLost:State::StopBox));
                pattern(24,raw,black);
                assert(p.step(raw,black).state==State::Stopped);
            } else {
                assert(r.state==State::Tracking && r.leftPWM>=0 && r.leftPWM<=255 &&
                       r.rightPWM>=0 && r.rightPWM<=255);
                assert(r.position>=-4 && r.position<=4);
            }
        }
    }
    p.reset();pattern(24,raw);auto center=p.step(raw);
    assert(center.position==0 && center.leftPWM==170 && center.rightPWM==170);
    pattern(128,raw);auto right=p.step(raw);
    assert(right.position==4 && right.leftPWM>right.rightPWM && right.leftPWM==255);
    p.reset();pattern(1,raw);auto left=p.step(raw);
    assert(left.position==-4 && left.leftPWM<left.rightPWM);
    p.reset();pattern(3,raw);auto fraction=p.step(raw);
    assert(std::fabs(fraction.position+3.5f)<0.001f);
    std::cerr<<"PASS: 512 input/polarity checks, center, left/right correction, fractional centroid, latch, and PWM saturation\n";

    // Demonstration input sweep; outputs are computed by the same controller.
    int masks[]={24,8,12,4,24,48,32,64,128,24,0};
    p.reset();
    std::cout<<"sample,mask,error,leftPWM,rightPWM,state\n";
    for(int i=0;i<int(sizeof(masks)/sizeof(masks[0]));++i) {
        pattern(masks[i],raw); auto r=p.step(raw);
        std::cout<<i<<','<<masks[i]<<','<<r.position<<','<<r.leftPWM<<','
                 <<r.rightPWM<<','<<int(r.state)<<'\n';
    }
}
