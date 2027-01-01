/* Native production-encoder oracle for the GBA's scripted modem.
 * Intentionally includes the digital transmitter to exercise its actual
 * private mapping functions, like v90_reneg_silence_test.c, never audio. */
#include "../../v90.c"
#include "../../v90_analogue_tx.h"
#include "spandsp/private/bitstream.h"
#include "spandsp/private/power_meter.h"
#include "spandsp/private/logging.h"
#include "spandsp/private/v34.h"
#include <assert.h>

static void emit_bits(const char *name,const uint8_t *bits,int n,bool packed) {
    printf("#define %s_N %d\nstatic const uint8_t %s[%d]={\n",name,n,name,n);
    for(int i=0;i<n;i++) {
        printf("%u,",packed?(bits[i/8]>>(i%8))&1:bits[i]&1);
        if(i%32==31) puts("");
    }
    puts("\n};");
}
static uint32_t crc=2166136261u,count,up_crc=2166136261u,up_count;
static void up(v90_analogue_tx_t *a,unsigned n) {
    while(n--) {
        float re,im;v90_analogue_tx_get_symbol(a,&re,&im);
        up_crc=(up_crc^(uint16_t)(int16_t)lrintf(re*16383))*16777619u;
        up_crc=(up_crc^(uint16_t)(int16_t)lrintf(im*16383))*16777619u;
        up_count++;
    }
}
static void cw(uint8_t a) { crc=(crc^a)*16777619u; count++; }
static uint64_t flags(unsigned *pos,int d) {
    uint64_t w=0;
    for(int i=0;i<d;i++) {
        w|=(uint64_t)((0x7e>>(*pos&7))&1)<<i;
        ++*pos;
    }
    return w;
}
static void data_ref(v90_state_t *s,vpcm_cp_frame_t *cp) {
    assert(v90_configure_data_mapper(s,cp));
    for(int n=0;n<288;n++) cw(v90_data_mapper_ones_codeword(s));
    unsigned p=0;
    for(int n=0;n<1334;n++) {
        assert(v90_data_mapper_fill_frame(s,flags(&p,42)));
        for(int j=0;j<6;j++) cw(s->data_mapper_frame[j]);
        s->data_mapper_frame_pos=6;
    }
}
static void info_d(uint8_t *buf,int n,bool info1) {
    int p=0;
    memset(buf,0,32);
    v90_bits_put(buf,&p,V90_INFO_FILL_AND_SYNC_BITS,12);
    if(!info1) {
        v90_bits_put(buf,&p,0x1ff,9); /* capability bits 12..20 */
        v90_bits_put(buf,&p,0,4);     /* 21..24 */
        v90_bits_put(buf,&p,1,1);     /* 25: 1664-point */
        v90_bits_put(buf,&p,0,3);     /* 26..28 */
        v90_bits_put(buf,&p,7,4);     /* -13 dBm0 nominal */
        v90_bits_put(buf,&p,11,5);    /* -6 dBm0 max */
        v90_bits_put(buf,&p,1,1);     /* codec-output measurement */
        v90_bits_put(buf,&p,0,3);     /* mu-law, no 3429, reserved */
    } else {
        v90_bits_put(buf,&p,0,13);    /* power reductions and MD */
        for(int i=0;i<6;i++) {
            v90_bits_put(buf,&p,0,1); /* low carrier */
            v90_bits_put(buf,&p,0,4); /* no pre-emphasis */
            v90_bits_put(buf,&p,i==5?0:i==4?13:10,4);
        }
        v90_bits_put(buf,&p,0,10);
    }
    int end=p;
    uint16_t c=v90_crc_bit_block(buf,12,end-1,0xffff);
    v90_bits_put(buf,&p,c,16);
    v90_bits_put(buf,&p,15,4);
    assert(p==n);
}
int main(void) {
    /* Same independent scripted events as the GBA, using actual
     * production bit encoders. No samples or codeword arrays are embedded. */
    uint8_t b[1024],mp[V90_MP_MAX_BITS],jd[72],cpbits[VPCM_CP_MAX_BITS];
    int n;
    v90_state_t *s=v90_init_data_pump(V90_LAW_ULAW);
    assert(s);
    v90_info0a_t i0;v90_info1a_t i1;
    v90_info0a_init(&i0);v90_info1a_init(&i1);
    i1.u_info=80;i1.upstream_symbol_rate_code=4;i1.downstream_rate_code=6;
    puts("/* Generated protocol message bits and coefficients from production encoders. No audio. */");
    assert(v90_build_info0a_bits(b,sizeof b,&i0));emit_bits("INFO0A",b,V90_INFO0A_BITS,true);
    info_d(b,62,false);emit_bits("INFO0D",b,62,true);
    assert(v90_build_info1a_bits(b,sizeof b,&i1));emit_bits("INFO1A",b,V90_INFO1A_BITS,true);
    info_d(b,109,true);emit_bits("INFO1D",b,109,true);
    v90_dil_desc_t dil={0};
    dil.n=8;dil.lsp=6;dil.ltp=6;
    const uint8_t train[]={8,24,40,56,64,72,80,88};
    for(int i=0;i<8;i++){ dil.h[i]=31;dil.ref[i]=16*i+4;dil.train_u[i]=train[i]; }
    for(int i=0;i<6;i++){dil.sp[i]=i<3;dil.tp[i]=(i&1)==0;}
    assert(v90_build_dil_descriptor_bits(b,sizeof b,&n,&dil));
    emit_bits("JA_BITS",b,n,true);
    v90_start_phase3(s,80);
    assert(v90_copy_jd_bits(s,jd,72)==72);
    emit_bits("JD_BITS",jd,72,false);
    vpcm_cp_frame_t cpt,cp,cpprime;
    vpcm_cp_init(&cpt);
    cpt.v90_compatibility=false;cpt.drn=4;cpt.upstream_rate_mask=0x1fff;
    vpcm_cp_mask_set(cpt.masks[0],72,true);vpcm_cp_mask_set(cpt.masks[0],88,true);
    assert(vpcm_cp_encode_modulated_bits(&cpt,4,cpbits,&n));
    emit_bits("CPT_BITS",cpbits,n,false);
    assert(v90_configure_phase4_mapper(s,&cpt));
    n=v90_copy_phase4_mp_bits(s,mp,sizeof mp);assert(n>0);
    emit_bits("MP_BITS",mp,n,false);
    assert(v90_build_mp_type0(s,true));
    n=v90_copy_phase4_mp_bits(s,mp,sizeof mp);assert(n>0);
    emit_bits("MPA_BITS",mp,n,false);
    vpcm_cp_init(&cp);cp.v90_compatibility=true;cp.drn=22;cp.upstream_rate_mask=0x1fff;
    for(int u=25;u<=88;u++)vpcm_cp_mask_set(cp.masks[0],u,true);
    cpprime=cp;cpprime.acknowledge=true;
    assert(vpcm_cp_encode_modulated_bits(&cp,4,cpbits,&n));emit_bits("CP_BITS",cpbits,n,false);
    assert(vpcm_cp_encode_modulated_bits(&cpprime,4,cpbits,&n));emit_bits("CPA_BITS",cpbits,n,false);
    v90_analogue_tx_config_t cfg={0};
    cfg.baud_rate_code=4;cfg.dil=dil;
    v90_analogue_tx_t *a=v90_analogue_tx_init(&cfg);assert(a);
    for(int i=0;i<300 && v90_analogue_tx_stage(a)==V90A_TX_INITIAL_SILENCE;i++){
        float x,y;v90_analogue_tx_get_symbol(a,&x,&y);
    }
    assert(v90_analogue_tx_stage(a)==V90A_TX_S);
    up(a,128+16+288+2048+6*v90_dil_descriptor_bit_len(&dil)/2);
    assert(v90_analogue_tx_stage(a)==V90A_TX_JA);
    v90_analogue_tx_sd_bar_seen(a);v90_analogue_tx_jd_seen(a);
    up(a,128);v90_analogue_tx_jd_prime_seen(a);up(a,16);
    v90_analogue_tx_dil_enough(a);up(a,128+16);
    assert(v90_analogue_tx_stage(a)==V90A_TX_PHASE4);
    assert(v90_analogue_tx_start_phase4(a,&cpt,&cp,false));
    {float x,y;v90_analogue_tx_get_symbol(a,&x,&y);}
    int cpn=vpcm_cp_bit_length(&cp)/2*8,cptn=vpcm_cp_bit_length(&cpt)/2*8;
    up(a,cptn-1);v90_analogue_tx_r_transition_seen(a);up(a,1);
    assert(v90_analogue_tx_stage(a)==V90A_TX_CP);
    up(a,cpn-1);v90_analogue_tx_mp_seen(a);up(a,1);
    assert(v90_analogue_tx_stage(a)==V90A_TX_CP_PRIME);
    up(a,cpn-1);v90_analogue_tx_mp_prime_seen(a);up(a,1);
    assert(v90_analogue_tx_stage(a)==V90A_TX_E);
    up(a,10);assert(v90_analogue_tx_data_due(a));v90_analogue_tx_free(a);
    /* B1's V.34 shell/trellis mapper is not ported to GBA yet. B1 is a
     * finite all-ones training vector; export its actual normalized
     * CONSTELLATION POINTS, not audio, for the on-device RRC modulator. */
    v34_state_t *v=v34_init(NULL,3200,31200,true,true,NULL,NULL,NULL,NULL);
    assert(v && v34_v90_begin_tx_data(v,13,0,0,0,NULL)==0);
    int b1n=v->tx.parms.p*8;
    printf("#define UP_B1_N %d\nstatic const int16_t UP_B1_IQ[%d][2]={\n",b1n,b1n);
    for(int i=0;i<b1n;i++){
        complexf_t z=v->tx.current_getbaud(v);
        int re=(int)lrintf(z.re*16383/4.4843f),im=(int)lrintf(z.im*16383/4.4843f);
        assert(re>=-32768&&re<=32767&&im>=-32768&&im<=32767);
        printf("{%d,%d},\n",re,im);
        up_crc=(up_crc^(uint16_t)(int16_t)re)*16777619u;
        up_crc=(up_crc^(uint16_t)(int16_t)im)*16777619u;up_count++;
    }
    puts("};");v34_free(v);
    printf("#define EXPECT_UP_COUNT %uu\n#define EXPECT_UP_CRC UINT32_C(0x%08x)\n",up_count,up_crc);
    puts("static const int16_t PP_IQ[48][2]={");
    for(int i=0;i<48;i++){float a,b;v90_analogue_tx_pp_symbol(i,&a,&b);printf("{%d,%d},\n",(int)lrintf(16383*a),(int)lrintf(16383*b));}
    puts("};");

    /* Exact downstream codeword oracle: every generated symbol through Ed,
     * B1d and one second of HDLC-idle data. Script transitions are explicit. */
    s->u_info=80;s->tx_phase=V90_TX_SD;s->sample_count=0;s->rep_count=0;
    for(int i=0;i<384+48;i++)cw(v90_phase3_codeword(s));
    assert(s->tx_phase==V90_TX_TRN1D);
    /* Force selected duration independently of the environment cache. */
    for(int i=0;i<8004;i++) {
        int sign=v90_scramble_bit(&s->scrambler,1);s->diff_enc=sign;
        cw(v90_pcm_signed_codeword(s->law,80,sign));
    }
    for(int i=0;i<32*72+12;i++){
        unsigned input=i<32*72?jd[i%72]:0;
        s->diff_enc^=v90_scramble_bit(&s->scrambler,input);
        cw(v90_pcm_signed_codeword(s->law,80,s->diff_enc));
    }
    uint8_t dilbuf[6144];
    assert(v90_dil_generate_codewords(V90_LAW_ULAW,&dil,dilbuf,sizeof dilbuf)==sizeof dilbuf);
    for(unsigned i=0;i<sizeof dilbuf;i++)cw(dilbuf[i]);
    for(int i=0;i<384;i++) cw(v90_ri_codeword(s,i,false));
    for(int i=0;i<24;i++) cw(v90_ri_codeword(s,i,true));
    assert(v90_configure_phase4_mapper(s,&cpt));
    for(int i=0;i<8004;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_ONES));
    for(int ack=0;ack<2;ack++){
        assert(v90_build_mp_type0(s,ack));
        for(int r=0;r<32;r++){
            s->mp_bit_pos=0;
            for(int i=0;i<s->mp_nbits/12*6;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_MP));
        }
    }
    for(int i=0;i<12;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_ZEROS));
    data_ref(s,&cp);
    printf("#define EXPECT_DS0_COUNT %uu\n#define EXPECT_DS0_CRC UINT32_C(0x%08x)\n",count,crc);
    v90_free(s);
    return 0;
}
