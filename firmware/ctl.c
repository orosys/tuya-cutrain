/* SWIM live control for motor_test.c (no reset). Status block at 0x0280.
 * usage: ctl status | watch [sec] | run cycle|ccw|cw [run_ms] [cycles] [noguard] | stop */
#include "link.h"
#define BASE 0x0280
#define LEN  0x48
static void put(int addr,const uint8_t *d,int n){
    uint8_t c[16]={0xf4,10,0,(uint8_t)n,0,0,(uint8_t)(addr>>8),(uint8_t)addr};
    if(n>8)fail("put size");
    memcpy(c+8,d,n);transfer(2,c,16);status();
}
static void put16(int addr,unsigned v){uint8_t b[2]={v>>8,v&255};put(addr,b,2);}
static void readall(uint8_t *b){fetch(BASE,32,b);fetch(BASE+32,32,b+32);fetch(BASE+64,LEN-64,b+64);}
static unsigned w(const uint8_t *p){return (p[0]<<8)|p[1];}
static const char *st[]={"IDLE","SETTLE","RAMP","FULL","COAST","PAUSE"};
static const char *why[]={"-","TIME_OK","NOSTART","STALL","BUTTON","HOST","OVERCURRENT"};
static void show(const uint8_t *b,int brief){
    if(b[0]!='C'||b[1]!='L')fail("status magic missing (firmware not running?)");
    printf("state=%s dir=%s duty=%u%% hall=%u adc=%u tick=%u runs=%u",
      b[4]<6?st[b[4]]:"?",b[5]?"CW":"CCW",b[6],b[7],w(b+10),w(b+8),b[12]);
    if(brief){putchar('\n');return;}
    printf(" reset=%02x\n cfg run=%ums ramp=%ums start=%ums lost=%ums oc=%u flags=%u cycles=%u\n",
      b[13],w(b+14),w(b+16),w(b+18),w(b+20),w(b+22),b[24],b[25]);
    for(int d=0;d<2;d++){const uint8_t *l=b+0x20+d*20;
      unsigned f=w(l+6);
      printf(" %s: why=%s edges=%u pos=%d bad=%u first=%s%u run=%ums full=%ums adc_max=%u adc_full_avg=%u coast_edges=%u\n",
        d?"CW ":"CCW",l[18]<7?why[l[18]]:"?",w(l),(int16_t)w(l+2),w(l+4),f==0xffff?"none/":"",f==0xffff?0:f,
        w(l+8),w(l+10),w(l+12),w(l+14),w(l+16));}
}
int main(int argc,char **argv){
    if(argc<2)fail("usage: status|watch|run|stop");
    if(libusb_init(NULL))fail("usb");
    h=libusb_open_device_with_vid_pid(NULL,0x0483,0x3748);
    if(!h||libusb_claim_interface(h,0))fail("ST-LINK");
    attach();
    uint8_t b[LEN];
    if(!strcmp(argv[1],"status")){readall(b);show(b,0);}
    else if(!strcmp(argv[1],"stop")){uint8_t c=0xff;put(BASE+3,&c,1);puts("stop sent");}
    else if(!strcmp(argv[1],"run")){
        uint8_t cmd=1;
        if(argc>2){if(!strcmp(argv[2],"ccw"))cmd=2;else if(!strcmp(argv[2],"cw"))cmd=3;else if(strcmp(argv[2],"cycle"))fail("cycle|ccw|cw");}
        readall(b);if(b[0]!='C'||b[1]!='L')fail("firmware not running");
        if(b[4])fail("not idle");
        unsigned run=argc>3?atoi(argv[3]):5000;if(run<200||run>30000)fail("run_ms 200..30000");
        unsigned cyc=argc>4?atoi(argv[4]):1;if(cyc<1||cyc>20)fail("cycles 1..20");
        uint8_t fl=(argc>5&&!strcmp(argv[5],"noguard"))?1:0;
        put16(BASE+0x0e,run);
        uint8_t fc[2]={fl,(uint8_t)cyc};put(BASE+0x18,fc,2);
        put(BASE+3,&cmd,1);
        printf("run sent cmd=%u run=%ums cycles=%u flags=%u\n",cmd,run,cyc,fl);
        argv[1]="watch";argc=2;
    }
    if(!strcmp(argv[1],"watch")){
        double t0=now(),lim=argc>2?atof(argv[2]):120;int seen=0;
        while(now()-t0<lim){
            readall(b);printf("t=%6.2f ",now()-t0);show(b,1);fflush(stdout);
            if(b[4])seen=1;else if(seen)break;
            usleep(150000);
        }
        readall(b);show(b,0);
    }
    libusb_release_interface(h,0);libusb_close(h);libusb_exit(NULL);
    return 0;
}
