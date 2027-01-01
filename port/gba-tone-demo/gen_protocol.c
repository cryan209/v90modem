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
#include "../../v90_dil_presets.h"
#include "../../v8bis_fsm.h"
#include "../../v8bis_msg.h"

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
static void data_ref(v90_state_t *s,vpcm_cp_frame_t *cp,unsigned frames) {
    assert(v90_configure_data_mapper(s,cp));
    for(int n=0;n<288;n++) cw(v90_data_mapper_ones_codeword(s));
    unsigned p=0;
    for(unsigned n=0;n<frames;n++) {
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
static void emit_array(const char *name,const uint8_t *data,unsigned n) {
    printf("#define %s_N %u\nstatic const uint8_t %s[%u]={",name,n,name,n);
    for(unsigned i=0;i<n;i++)printf("%u,",data[i]);
    puts("};");
}
/* Generate actual MRe -> ESr/MS -> ACK(1) using the native FSM. This is
 * a separate V.8bis demonstration, not a claim that MS selected V.90. */
static void v8bis_ref(void) {
    v8bis_fsm_cfg_t ci,cr;
    v8bis_fsm_t i,r;v8bis_action_t a;
    uint8_t info[64],bits[V8BIS_MAX_FRAME_BITS];
    v8bis_fsm_cfg_default(&ci);
    ci.auto_answer_call=true;ci.answering_station=true;
    ci.caps.id_npar1=V8BIS_ID_V8;
    ci.caps.s_spar1=V8BIS_S_DATA;
    ci.caps.data[0]=V8BIS_DATA_V42|V8BIS_DATA_V42BIS;
    ci.caps.data[1]=V8BIS_DATA2_V34;
    cr=ci;cr.answering_station=false;
    v8bis_fsm_init(&i,&ci);v8bis_fsm_init(&r,&cr);
    assert(v8bis_fsm_initiate(&i,V8BIS_INIT_MR));
    assert(v8bis_fsm_next_action(&i,&a) && a.type==V8BIS_ACT_SIGNAL && a.sig==V8BIS_SIG_MRE);
    v8bis_fsm_signal(&r,a.sig,a.responding_set);
    assert(v8bis_fsm_next_action(&r,&a) && a.type==V8BIS_ACT_MESSAGES &&
        a.es==V8BIS_ES_ESR && a.n_msg==1 && a.msg[0].type==V8BIS_MT_MS);
    int n=v8bis_msg_encode(&a.msg[0],info,sizeof info);assert(n>0);
    size_t nb=v8bis_frame_encode(info,n,30,2,1,bits,sizeof bits);assert(nb);
    emit_bits("BIS_MS",bits,(int)nb,false);
    v8bis_msg_t decoded;assert(v8bis_msg_decode(info,n,&decoded)==0);
    v8bis_fsm_signal(&i,V8BIS_SIG_ESR,true);v8bis_fsm_message(&i,&decoded);
    assert(v8bis_fsm_next_action(&i,&a) && a.type==V8BIS_ACT_MESSAGES && a.n_msg==1);
    n=v8bis_msg_encode(&a.msg[0],info,sizeof info);assert(n>0);
    nb=v8bis_frame_encode(info,n,30,2,1,bits,sizeof bits);assert(nb);
    emit_bits("BIS_ACK",bits,(int)nb,false);
    assert(v8bis_msg_decode(info,n,&decoded)==0);
    v8bis_fsm_message(&r,&decoded);
    assert(i.state==V8BIS_S_MS_MODE && r.state==V8BIS_S_MS_MODE);
}
static int flag_bit(void *ptr){unsigned *p=ptr;return (0x7e>>((*p)++&7))&1;}
int main(int argc,char **argv) {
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
    unsigned profile=argc>1?(unsigned)atoi(argv[1]):0;
    v90_dil_desc_t dil={0};
    if(profile==0)assert(v90_dil_preset_load(V90_DIL_PRESET_DEFAULT_JA,&dil));
    else if(profile==1)assert(v90_dil_load_smartlink_adi(&dil));
    else if(profile==2)assert(v90_dil_load_cx93001(&dil));
    else if(profile==3)assert(v90_dil_preset_load(V90_DIL_PRESET_COURIER_STYLE,&dil));
    else if(profile==4)assert(v90_dil_preset_load(V90_DIL_PRESET_MEASUREMENT,&dil));
    else return 2;
    const char *names[]={"V90MODEM","SMARTLINK ADI","CONEXANT CX93001","COURIER STYLE","V90 FULL DUPLEX"};
    printf("#define DIL_NAME \"%s\"\n",names[profile]);
    emit_array("DIL_H",dil.h,8);emit_array("DIL_REF",dil.ref,8);
    emit_array("DIL_SP",dil.sp,dil.lsp);emit_array("DIL_TP",dil.tp,dil.ltp);
    emit_array("DIL_TRAIN",dil.train_u,dil.n);
    const unsigned dil_cycle=(unsigned)v90_dil_cycle_len(&dil);
    /* Finish on full-cycle boundary; at least 750ms, real profiles may be longer. */
    const unsigned dil_len= ((6000+dil_cycle-1)/dil_cycle)*dil_cycle;
    const unsigned trn1_len=profile==3?30000:profile==4?20004:8004;
    const unsigned ja_reps=profile==4?4:2,jd_reps=profile==4?8:32,
        mp_reps=profile==4?64:32,trn2_len=profile==4?4002:8004,
        frames=profile==4?2668:1334;
    /* Two complete Ja repetitions, not an arbitrary six repetitions. */
    printf("#define DIL_SAMPLES %uu\n#define TRN1_SAMPLES %uu\n#define JA_REPS %uu\n#define JD_REPS %uu\n#define MP_REPS %uu\n#define TRN2_SAMPLES %uu\n#define DATA_SAMPLES %uu\n",dil_len,trn1_len,ja_reps,jd_reps,mp_reps,trn2_len,frames*6);
    assert(v90_build_dil_descriptor_bits(b,sizeof b,&n,&dil));
    /* Validate that re-encoding a captured descriptor preserves its
     * requested DIL codewords, even if framing is canonicalised. */
    v90_dil_desc_t decoded_dil;
    assert(v90_parse_dil_descriptor(&decoded_dil,b,n));
    uint8_t *orig=malloc(dil_cycle),*roundtrip=malloc(dil_cycle);
    assert(orig&&roundtrip);
    assert(v90_dil_generate_codewords(V90_LAW_ULAW,&dil,orig,dil_cycle)==(int)dil_cycle);
    assert(v90_dil_generate_codewords(V90_LAW_ULAW,&decoded_dil,roundtrip,dil_cycle)==(int)dil_cycle);
    assert(memcmp(orig,roundtrip,dil_cycle)==0);
    free(orig);free(roundtrip);
    emit_bits("JA_BITS",b,n,true);
    v8bis_ref();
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
    up(a,128+16+288+2048+ja_reps*v90_dil_descriptor_bit_len(&dil)/2);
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
    unsigned flag_position=0;
    v34_state_t *v=v34_init(NULL,3200,31200,true,true,flag_bit,&flag_position,NULL,NULL);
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
    puts("};");
    if(profile==4){
        /* Finite native V.34 mapping fixture, NOT a PCM waveform. ARM7
         * generates the actual waveform from coordinates through its RRC. */
        const int ns=6400;
        printf("#define UP_DATA_N %d\nstatic const int16_t UP_DATA_IQ[%d][2] GBA_ROM_SYMBOLS={\n",ns,ns);
        for(int i=0;i<ns;i++){
            complexf_t z=v->tx.current_getbaud(v);
            int re=(int)lrintf(z.re*16383/4.4843f),im=(int)lrintf(z.im*16383/4.4843f);
            assert(re>=-32768&&re<=32767&&im>=-32768&&im<=32767);
            printf("{%d,%d},\n",re,im);
            up_crc=(up_crc^(uint16_t)(int16_t)re)*16777619u;
            up_crc=(up_crc^(uint16_t)(int16_t)im)*16777619u;up_count++;
        }
        assert(flag_position>60000);
        puts("};");
    }
    v34_free(v);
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
    for(int i=0;i<(int)trn1_len;i++) {
        int sign=v90_scramble_bit(&s->scrambler,1);s->diff_enc=sign;
        cw(v90_pcm_signed_codeword(s->law,80,sign));
    }
    for(int i=0;i<(int)jd_reps*72+12;i++){
        unsigned input=i<(int)jd_reps*72?jd[i%72]:0;
        s->diff_enc^=v90_scramble_bit(&s->scrambler,input);
        cw(v90_pcm_signed_codeword(s->law,80,s->diff_enc));
    }
    uint8_t *dilbuf=malloc(dil_len);assert(dilbuf);
    assert(v90_dil_generate_codewords(V90_LAW_ULAW,&dil,dilbuf,dil_len)==(int)dil_len);
    uint32_t dil_crc=2166136261u;
    for(unsigned i=0;i<dil_len;i++){cw(dilbuf[i]);dil_crc=(dil_crc^dilbuf[i])*16777619u;}
    printf("#define EXPECT_DIL_CRC UINT32_C(0x%08x)\n",dil_crc);
    free(dilbuf);
    unsigned cpt_speaker=((unsigned)cptn*8192+3199)/3200;
    unsigned cpt_ds0=(cpt_speaker-1)*8000/8192+1;
    unsigned ri_total=384+(6-cpt_ds0%6)%6+cpt_ds0;
    assert(ri_total%6==0);
    for(unsigned i=0;i<ri_total;i++) cw(v90_ri_codeword(s,i,false));
    for(int i=0;i<24;i++) cw(v90_ri_codeword(s,i,true));
    assert(v90_configure_phase4_mapper(s,&cpt));
    for(unsigned i=0;i<trn2_len;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_ONES));
    for(int ack=0;ack<2;ack++){
        assert(v90_build_mp_type0(s,ack));
        for(unsigned r=0;r<mp_reps;r++){
            s->mp_bit_pos=0;
            for(int i=0;i<s->mp_nbits/12*6;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_MP));
        }
    }
    for(int i=0;i<12;i++)cw(v90_phase4_codeword(s,V90_PHASE4_INPUT_ZEROS));
    data_ref(s,&cp,frames);
    printf("#define EXPECT_DS0_COUNT %uu\n#define EXPECT_DS0_CRC UINT32_C(0x%08x)\n",count,crc);
    v90_free(s);
    return 0;
}
