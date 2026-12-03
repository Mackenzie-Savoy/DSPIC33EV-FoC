#include "focalgo.h"
#include <libq.h>
#include <math.h>

 _Q16 kp1;
 _Q16 kp2;
 _Q16 kp3;
 _Q16 ki1;
 _Q16 ki2;
 _Q16 ki3;

_Q16 despeed;
_Q16 Iqref,Vq,Vd;
_Q16 parkcurrent[2];

static void park_clark_trans(int16_t i_a, int16_t i_b, uint16_t rawangle, _Q16* value ){
    //take raw angle 
    // 2pi*#poles / (size of look up table) = LSB OF LOOKUP
    // LSB OF LOOKUP/fIXED size = angle
    // for Q_16 2^-16, 15 pole, 2^14 as the table size this is 377
    _Q16 ia = ((int32_t)i_a)<<16;
    _Q16 ib = ((int32_t)i_b)<<16;
    _Q16 angle = ((_Q16)rawangle)*377;
    _Q16 sinang = _Q16sin(angle);
    _Q16 cosang = _Q16cos(angle);
    _Q16 i_beta = _Q16mpy(_Q16mac(0x20000, ib, ia), 0x000093CD); // i_beta = (2*ib + ia)/sqrt(3)
    _Q16 i_d = _Q16mac(ia, cosang, _Q16mpy(i_beta, sinang));
    _Q16 i_q = _Q16mac(_Q16neg(ia), sinang, _Q16mpy(i_beta, cosang));
    value[0] = i_d;
    value[1] = i_q;
   
    return;  
}

/* static void inverse_park_clark_trans(_Q16 voltq, _Q16 voltd, uint16_t rawangle, int16_t* value ){
    //take raw angle 
    // 2pi*#poles / (size of look up table) = desired LSB
    // desired LSB/float size = angle
    // for Q_16 2^-16, 15 pole, 2^14 as the table size this is 377
    _Q16 vr2;
    _Q16 vr3;
    _Q16 angle = (_Q16)((uint32_t)(rawangle)*377);
    _Q16 va = (_Q16)(voltd*_Q16cos(angle) - voltq*_Q16sin(angle));
    _Q16 vb = (_Q16)(voltd*_Q16sin(angle) + voltq*_Q16cos(angle));
    vr2 = (-1*vb+((_Q16)1.73205081*va))/2;
    vr3 = (-1*vb-((_Q16)1.73205081*va))/2;
    value[0] = vb;
    value[1] = vr2;
    value[2] = vr3; 
   
    return;  
} */

static _Q16 PID_con(_Q16 Kp,_Q16 Ki,_Q16 des,_Q16 mes){
    static _Q16 err_acc = 0;
    _Q16 val;
    _Q16 err;
    err = des - mes;
    err_acc += err;
    val = _Q16mac(Kp,err,_Q16mpy(Ki,err_acc));
    return val;
}
void foc_get_offset(int16_t curr_1, int16_t curr_2, uint16_t angle, _Q16* mag_angle, int32_t hall_speed){
    _Q16 parkcurrent[2];
    _Q16 interme;
    float vvd,vvq,flmag;
    kp1 = _Q16ftoi(0.0f);
    kp2 = _Q16ftoi(0.0f);
    kp3 = _Q16ftoi(0.0f);
    ki1 = _Q16ftoi(0.0f);
    ki2 = _Q16ftoi(0.0f);
    ki3 = _Q16ftoi(0.0f);
    despeed = _Q16ftoi(1.0f);
    park_clark_trans(curr_1,curr_2,angle,parkcurrent);//gives iq and id
    //park_clark_trans(1080,800,60,parkcurrent);//gives iq and id
    //begin implementation of FoC (all values are initial 0)
    Iqref = PID_con(kp1,ki1,despeed,(_Q16) (hall_speed<<16));
    
    Iqref = PID_con(kp1,ki1,despeed,_Q16ftoi(10.0f));
    Vq = PID_con(kp2,ki2,Iqref,parkcurrent[1]);
    //Vq = Iqref;
    //Vq = Iqref;
    Vd = PID_con(kp3,ki3,despeed,parkcurrent[0]);
    interme = _Q16mac(Vd,Vd,_Q16mpy(Vq,Vq));
    vvd = _itofQ16(Vd);
    vvq = _itofQ16(Vq);
    flmag = sqrt((vvd*vvd)+(vvq*vvq));
    mag_angle[0] = _Q16ftoi(flmag);
    mag_angle[1] = _Q16ftoi(atan2(vvq,vvd));
    mag_angle[3] = (_Q16) (hall_speed<<16);
    //mag_angle[0] = Vq;
   // mag_angle[1] = Vd;
   
 
    
    
    // send voltage cmd to the SVPWM implementation

}