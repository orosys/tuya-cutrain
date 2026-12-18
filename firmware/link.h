/* SWIM session. No processor reset, halt, start or motor commands. */
#include <libusb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
static libusb_device_handle *h;
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec/1e9;}
static void fail(const char *m){fprintf(stderr,"STOP %s\n",m);exit(2);}
static void transfer(unsigned char ep,uint8_t *p,int n){
    int done=0,r=libusb_bulk_transfer(h,ep,p,n,&done,500);
    if(r||done!=n){fprintf(stderr,"%s ep=%02x op=%02x %d/%d\n",libusb_error_name(r),ep,ep==2?p[0]:0,done,n);fail("USB");}
}
#define send(...) transfer(2,(uint8_t[16]){__VA_ARGS__},16)
#define recv(b,n) transfer(0x81,b,n)
static void status(void){
    uint8_t b[4];
    for(int i=0;i<50;i++){
        send(0xf4,9);recv(b,4);
        if(!b[0])return;
        if(b[0]!=1){fprintf(stderr,"SWIM code %02x\n",b[0]);fail("link not ready");}
        usleep(1000);
    }
    fail("timeout");
}
static void fetch(int addr,int n,uint8_t *data){
    send(0xf4,11,0,n,0,0,addr>>8,addr&255);status();
    send(0xf4,12);recv(data,n);
}
static uint8_t get(int addr){uint8_t b;fetch(addr,1,&b);return b;}
static void attach(void){
    uint8_t b[8];
    int a=libusb_clear_halt(h,2),c=libusb_clear_halt(h,0x81);
    fprintf(stderr,"USB endpoints=%d,%d\n",a,c);
    send(0xf1);recv(b,6);
    fprintf(stderr,"Adapter FW=%02x%02x vidpid=%02x%02x%02x%02x\n",b[0],b[1],b[2],b[3],b[4],b[5]);
    send(0xf5);recv(b,2);fprintf(stderr,"mode=%02x\n",b[0]);
    if(b[0]==0 || b[0]==1 || b[0]==4){send(0xf3,7);usleep(150000);}
    else if(b[0]!=3)fail("other debugger mode");
    if(b[0]!=3)send(0xf4,0);
    send(0xf4,13);recv(b,2);if(b[0]+256*b[1]<58)fail("buffer");
    send(0xf4,2,1);recv(b,8);
    fprintf(stderr,"link low speed\n");send(0xf4,3,0);status();
    fprintf(stderr,"bus entry (no system reset)\n");send(0xf4,4);status();fprintf(stderr,"check CSR\n");
    unsigned before=get(0x7f80);fprintf(stderr,"SWIM before=%02x\n",before);
    if(before&0x40)fail("bus unavailable");
    if((before&0xfd)!=0x20){send(0xf4,10,0,1,0,0,0x7f,0x80,0x20);status();}
    unsigned csr=get(0x7f80);
    if((csr&0xfd)!=0x20)fail("priority or accessibility");
    unsigned dm=get(0x7f99);
    fprintf(stderr,"CSR=%02x DM_CSR2=%02x\n",csr,dm);
    if(dm&8)fail("stalled");
}
