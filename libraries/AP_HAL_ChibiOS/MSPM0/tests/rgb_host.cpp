#include "../RgbStatus.h"
#include <cassert>
using namespace NodeRGB;
int main(){
    unsigned g=0;
    for(unsigned t=0;t<8000;++t){
        unsigned v=drive(t,white);
        if(t<2000) assert(v==green);
        else if(t<4000) assert(v==red);
        else if(t<6000){assert(v&red);g+=!!(v&green);}
        else assert(v==blue);
    }
    assert(g==500);
    for(unsigned fix=0;fix<=8;++fix){
        assert(status(10,fix,false,false)==magenta);
        assert(status(310,fix,false,false)==white);
        for(unsigned t=8000;t<12000;t++) assert(!(drive(t,status(t,fix,true,true))&~white));
    }
    assert(status(0,0,true,true)==red && status(600,0,true,true)==0);
    assert(status(0,1,true,true)==blue && status(300,1,true,true)==0);
    assert(status(0,2,true,true)==amber && status(700,2,true,true)==0);
    assert(status(0,3,true,true)==green && status(0,4,true,true)==cyan);
    assert(status(0,5,true,true)==cyan && status(250,5,true,true)==0);
    assert(status(0,6,true,true)==blue && status(150,6,true,true)==green);
}
