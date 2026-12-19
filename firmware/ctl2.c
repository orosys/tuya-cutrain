/* SWIM live control for curtain.c (no reset).
 * ctl2 status | watch [sec] | open | close | stop | goto <pct> | jog <0|1> <ms>
 *      | setcal <travel> <pos> | forget | flip | pair | report | clear | mark | teach
 *      | set <seek|stall|start|oc|ramp|end_pct|slow_pct|slow_duty|load|hand|opts|speed|back> <value> */
#include "link.h"
#include <stddef.h>
#include "status.h"
static Status st;
static uint16_t sw(uint16_t v){return (uint16_t)((v>>8)|(v<<8));}
static void put(int addr,const uint8_t *d,int n){
    uint8_t c[16]={0xf4,10,0,(uint8_t)n,0,0,(uint8_t)(addr>>8),(uint8_t)addr};
    memcpy(c+8,d,n);transfer(2,c,16);status();
}
static void put16(int off,unsigned v){uint8_t b[2]={v>>8,v&255};put(ST_BASE+off,b,2);}
static void put8(int off,unsigned v){uint8_t b=v;put(ST_BASE+off,&b,1);}
static void readst(void){
    uint8_t *p=(uint8_t*)&st;int n=sizeof st;
    for(int o=0;o<n;o+=32)fetch(ST_BASE+o,n-o>32?32:n-o,p+o);
    if(st.magic[0]!='C'||st.magic[1]!='2')fail("curtain firmware not running");
}
#define U(x) sw(st.x)
static const char *sn[]={"IDLE","SETTLE","RUN","COAST","BACK"};
static const char *wn[]={"-","ARRIVED","END_OPEN","END_CLOSE","OBSTACLE","USER","TIMEOUT","OVERCURRENT","NOSTART","SOFT_END","JOG_DONE","REVERSE",
  "OVERLOAD","WRONG_WAY","SENSOR","COAST_TIMEOUT","BLOCKED","FAULT","TEACH"};
#define NW (int)(sizeof wn/sizeof wn[0])
static void show(int full){
    printf("%-6s why=%-11s pos=%d target=%d travel=%u pct=%s%d duty=%u%% hall=%u adc=%u flags=%s%s%s%s%s%s",
      st.state<5?sn[st.state]:"?",st.why<NW?wn[st.why]:"?",(int16_t)U(pos),(int16_t)U(target),U(travel),
      st.pct==255?"?":"",st.pct==255?0:st.pct,st.duty,st.hall,U(adc_now),
      st.flags&F_CAL?"CAL ":"",st.flags&F_POSVALID?"POS ":"",st.flags&F_OPENDIR?"OPEN=CW ":"OPEN=CCW ",
      st.flags&F_OPENING?"opening ":"",st.flags&F_SEEK?"seek ":"",st.flags&F_SEAT?"seat ":"");
    if(st.fault)printf("FAULT=%s ",st.fault<NW?wn[st.fault]:"?");
    if(st.blocked)printf("BLOCKED ");
    if(st.version>=5 && st.block_why)
        printf("last_block=%s@%d ",st.block_why<NW?wn[st.block_why]:"?",(int16_t)U(block_pos));
    if(st.teach)printf("TEACH(open mark next) ");
    printf("speed=%u keys=%u ",st.speed,st.keys);
    printf("zb[net=%d rx=%u tx=%u err=%u last=%02x dp%u=%u]\n",st.net==255?-1:st.net,U(rx_frames),U(tx_frames),U(rx_err),st.last_rx_cmd,st.last_dp,st.last_dp_val);
    if(!full)return;
    printf(" last move: run=%ums edges=%u adc_max=%u coast_est=%u moves=%u bad_hall=%u tx_drop=%u reset=%02x tick=%u\n",
      U(run_ms),U(edges),U(adc_max),st.coast_est,U(moves),U(bad),U(tx_drop),st.reset_src,U(tick));
    printf(" dup=%u ee_gen=%u ee_err=%u opt_ok=%u\n",U(dup),st.ee_gen,st.ee_err,st.opt_ok);
    printf(" cfg: load=%u hand=%u opts=%s%s%s%s%s init=%u\n",U(cfg_load),st.cfg_hand,st.cfg_opts&O_HANDPULL?"handpull ":"",st.cfg_opts&O_OBSTLOCK?"obstlock ":"",st.cfg_opts&O_HANDASSIST?"handassist ":"",st.cfg_opts&O_BOOTINIT?"bootinit ":"",st.cfg_opts&O_SLOW?"slow":"",st.init_stage);
    printf(" cfg: seek=%u stall=%u start=%u oc=%u ramp=%u end_pct=%u slow_pct=%u slow_duty=%u assist=%u seat_coast=%u back=%u counts (%u ms max)\n",
      U(cfg_seek_ms),U(cfg_stall_ms),U(cfg_start_ms),U(cfg_oc),U(cfg_ramp_ms),st.cfg_end_pct,st.cfg_slow_pct,st.cfg_slow_duty,st.assist,st.seat_coast,st.cfg_back_ms,st.cfg_back_ms*8);

}
static void command(uint8_t c,unsigned a,unsigned b){
    put16(offsetof(Status,arg),a);put16(offsetof(Status,arg2),b);put8(offsetof(Status,cmd),c);
}
int main(int argc,char **argv){
    if(argc<2)fail("usage");
    if(libusb_init(NULL))fail("usb");
    h=libusb_open_device_with_vid_pid(NULL,0x0483,0x3748);
    if(!h||libusb_claim_interface(h,0))fail("ST-LINK");
    attach();
    readst();
    const char *c=argv[1];int watch=1;
    if(!strcmp(c,"gpio")){                 /* log GPIO input changes + Zigbee frames (button/LED hunt) */
        double t0=now(),lim=argc>2?atof(argv[2]):60;uint8_t r[20],p[20];
        static const char *pn[]={"PA","PB","PC","PD"};
        /* ignore: PB4/5 hall, PC3 relay, PC5 gate, PD1 SWIM, PD5/6 UART */
        static const uint8_t ign[4]={0x00,0x30,0x28,0x62};
        fetch(0x5000,20,p);
        for(int k=0;k<4;k++)printf("%s ODR=%02x IDR=%02x DDR=%02x CR1=%02x CR2=%02x\n",pn[k],p[k*5],p[k*5+1],p[k*5+2],p[k*5+3],p[k*5+4]);
        unsigned rx0=U(rx_frames);uint8_t net0=st.net,lc0=st.last_rx_cmd,k0=st.keys;
        printf("zb rx=%u net=%d keys=%u -- watching %.0f s\n",rx0,net0==255?-1:net0,k0,lim);fflush(stdout);
        int blink=argc>3&&!strcmp(argv[3],"blinkpa1");double tb=0;int on=0;
        if(blink){uint8_t v=0x02;put(0x5000,(uint8_t[]){0},1);v=p[2]|0x02;put(0x5002,&v,1);v=p[3]|0x02;put(0x5003,&v,1);}
        while(now()-t0<lim){
            if(blink){double e=now()-t0-tb;if(!on&&e>=0.9){uint8_t v=0x02;put(0x5000,&v,1);on=1;tb=now()-t0;}
                else if(on&&e>=0.1){uint8_t v=0;put(0x5000,&v,1);on=0;tb=now()-t0;}}
            fetch(0x5000,20,r);
            for(int k=0;k<4;k++){uint8_t d=(uint8_t)((r[k*5+1]^p[k*5+1])&~ign[k]&~(k==2?0x80:0)&~(k==0&&blink?0x02:0));
                if(d){printf("t=%7.2f %s IDR %02x -> %02x (bits",now()-t0,pn[k],p[k*5+1],r[k*5+1]);
                    for(int b2=0;b2<8;b2++)if(d&(1<<b2))printf(" P%c%d=%d",'A'+k,b2,(r[k*5+1]>>b2)&1);puts(")");fflush(stdout);}}
            { static int n7,h7,t7;static double tw;n7++;h7+=(r[11]>>7)&1;t7+=((r[11]^p[11])>>7)&1;
              if(now()-t0-tw>=5){printf("t=%7.2f PC7 high %d%% toggles %d/5s\n",now()-t0,n7?h7*100/n7:0,t7);fflush(stdout);n7=h7=t7=0;tw=now()-t0;}}
            memcpy(p,r,20);
            readst();
            if(U(rx_frames)!=rx0||st.net!=net0||st.keys!=k0){
                printf("t=%7.2f zb rx %u->%u last=%02x net=%d keys=%u\n",now()-t0,rx0,U(rx_frames),st.last_rx_cmd,st.net==255?-1:st.net,st.keys);fflush(stdout);
                rx0=U(rx_frames);net0=st.net;k0=st.keys;lc0=st.last_rx_cmd;}
            usleep(20000);
        }
        if(blink){uint8_t v=0;put(0x5000,&v,1);v=p[2]&~0x02;put(0x5002,&v,1);puts("PA1 back to input");}
        (void)lc0;return 0;
    }
    if(!strcmp(c,"poke")&&argc>3){uint8_t v=(uint8_t)strtol(argv[3],0,16);put((int)strtol(argv[2],0,16),&v,1);
        printf("%s <- %02x, now %02x\n",argv[2],v,get((int)strtol(argv[2],0,16)));return 0;}
    if(!strcmp(c,"status")){watch=0;}
    else if(!strcmp(c,"watch"))watch=1;
    else if(!strcmp(c,"open"))command(C_OPEN,0,0);
    else if(!strcmp(c,"close"))command(C_CLOSE,0,0);
    else if(!strcmp(c,"stop"))command(C_STOP,0,0);
    else if(!strcmp(c,"goto")&&argc>2)command(C_GOTO,atoi(argv[2]),0);
    else if(!strcmp(c,"jog")&&argc>3)command(C_JOG,atoi(argv[2]),atoi(argv[3]));
    else if(!strcmp(c,"setcal")&&argc>3){command(C_SETCAL,atoi(argv[2]),atoi(argv[3]));watch=0;}
    else if(!strcmp(c,"forget")){command(C_FORGET,0,0);watch=0;}
    else if(!strcmp(c,"flip")){command(C_FLIP,0,0);watch=0;}
    else if(!strcmp(c,"pair")){command(C_PAIR,0,0);watch=0;}
    else if(!strcmp(c,"report")){command(C_REPORT,0,0);watch=0;}
    else if(!strcmp(c,"clear")){command(C_CLEAR,0,0);watch=0;}
    else if(!strcmp(c,"mark")){command(C_MARK,0,0);watch=0;}
    else if(!strcmp(c,"teach")||!strcmp(c,"mark")){puts("removed in v5: use init (or both keys 2-10 s)");return 1;}
    else if(!strcmp(c,"init")){command(C_INIT,0,0);}
    else if(!strcmp(c,"set")&&argc>3){
        struct{const char*n;int off,sz;}f[]={{"seek",offsetof(Status,cfg_seek_ms),2},{"stall",offsetof(Status,cfg_stall_ms),2},
          {"start",offsetof(Status,cfg_start_ms),2},{"oc",offsetof(Status,cfg_oc),2},{"ramp",offsetof(Status,cfg_ramp_ms),2},
          {"end_pct",offsetof(Status,cfg_end_pct),1},{"slow_pct",offsetof(Status,cfg_slow_pct),1},{"slow_duty",offsetof(Status,cfg_slow_duty),1},
          {"load",offsetof(Status,cfg_load),2},{"back",offsetof(Status,cfg_back_ms),1},{"hand",offsetof(Status,cfg_hand),1},{"opts",offsetof(Status,cfg_opts),1},
          {"speed",offsetof(Status,speed),1}};
        int nf=sizeof f/sizeof f[0],k;for(k=0;k<nf&&strcmp(f[k].n,argv[2]);k++);
        if(k==nf)fail("field");
        if(f[k].off==offsetof(Status,cfg_back_ms)){
            char *end;
            long steps=strtol(argv[3],&end,10);
            if(end==argv[3]||*end||steps<0||steps>BACK_MAX)fail("back requires 0..25 steps");
            readst();
            if(st.version<7 && steps>12)fail("older firmware supports at most 12 steps");
            if(st.state!=ST_IDLE||st.init_stage||st.fault||st.blocked)fail("back requires normal idle");
        }
        if(f[k].sz==2)put16(f[k].off,atoi(argv[3]));else put8(f[k].off,atoi(argv[3]));
        watch=0;
    } else fail("unknown command");
    if(!watch){usleep(100000);readst();show(1);}
    else{
        double t0=now(),lim=(!strcmp(c,"watch")&&argc>2)?atof(argv[2]):90;int moved=0;
        usleep(50000);
        while(now()-t0<lim){readst();printf("t=%6.2f ",now()-t0);show(0);fflush(stdout);
            if(st.state)moved=1;else if(moved||now()-t0>1.0)break;usleep(200000);}
        readst();show(1);
    }
    libusb_release_interface(h,0);libusb_close(h);libusb_exit(NULL);
    return 0;
}
