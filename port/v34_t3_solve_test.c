/* Exercise both double solvers with known solutions, including correlated
 * normal equations with near-dependent columns. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../spandsp-master/src/v34rx_t3_solve.h"

#define NMAX 164
static double a[NMAX*NMAX], m[NMAX*NMAX], rows[NMAX*NMAX];
static double rhs[NMAX], b[NMAX], x[NMAX], y[NMAX], truth[NMAX];
static uint32_t rng=25371;
static double rnd(void)
{
    rng=rng*1664525u+1013904223u;
    return ((double)(rng>>8)-8388608.0)/8388608.0;
}
static void build(int n,int mode)
{
    for(int i=0;i<n;i++)
    {
        double shared = rnd();
        truth[i] = rnd();
        for(int j=0;j<n;j++)
            rows[i*n+j] = mode ? shared + 0.01*rnd() : rnd();
    }
    double trace=0;
    for(int i=0;i<n;i++)
        for(int j=0;j<n;j++)
        {
            double sum=0;
            for(int k=0;k<n;k++) sum+=rows[k*n+i]*rows[k*n+j];
            a[i*n+j]=sum;
            if(i==j) trace+=sum;
        }
    for(int i=0;i<n;i++) a[i*n+i]+=trace*(mode==2 ? 1e-9 : 1e-6);
    for(int i=0;i<n;i++)
    {
        rhs[i]=0;
        for(int j=0;j<n;j++) rhs[i]+=a[i*n+j]*truth[j];
    }
}
static bool solve(int n,int forward,double *out)
{
    memcpy(m,a,n*n*sizeof(double));
    memcpy(b,rhs,n*sizeof(double));
    return v34_t3_solve(m,b,out,n,forward);
}
static double error(const double *v,const double *w,int n)
{
    double d=0,p=0;
    for(int i=0;i<n;i++) { double e=v[i]-w[i]; d+=e*e; p+=w[i]*w[i]; }
    return sqrt(d/(p>0?p:1));
}
static double residual(const double *v,int n)
{
    double z[NMAX];
    for(int i=0;i<n;i++)
    {
        z[i]=0;
        for(int j=0;j<n;j++) z[i]+=a[i*n+j]*v[j];
    }
    return error(z,rhs,n);
}
int main(int argc,char **argv)
{
    if(argc>1)
    {
        int forward=atoi(argv[1]),n=argc>2?atoi(argv[2]):82;
        struct timespec t,u;
        if(n<1 || n>NMAX) return 1;
        build(n,1);
        clock_gettime(CLOCK_MONOTONIC,&t);
        double sum=0;
        for(int i=0;i<100;i++)
        {
            if(!solve(n,forward,x)) return 1;
            sum+=x[i%n];
        }
        clock_gettime(CLOCK_MONOTONIC,&u);
        printf("n=%d forward=%d sum=%.12g seconds=%.6f\n",n,forward,sum,
               u.tv_sec-t.tv_sec+(u.tv_nsec-t.tv_nsec)*1e-9);
        return 0;
    }
    const int dims[]={1,2,21,42,82,164};
    double worst_diff=0,worst_res=0,worst_truth=0;
    int count=0;
    for(unsigned d=0;d<sizeof dims/sizeof dims[0];d++)
        for(int mode=0;mode<3;mode++)
            for(int trial=0;trial<5;trial++)
            {
                int n=dims[d];
                build(n,mode);
                if(!solve(n,0,x)||!solve(n,1,y)) return 1;
                double diff=error(y,x,n),r=residual(y,n),e=error(y,truth,n);
                if(diff>worst_diff) worst_diff=diff;
                if(r>worst_res) worst_res=r;
                if(e>worst_truth) worst_truth=e;
                if(!(diff<1e-5 && r<1e-10 && e<1e-5)) return 2;
                count++;
            }
    /* Pivot swaps and singular rejection. */
    const double pivot_a[]={0,2,3,4},pivot_b[]={4,11};
    memcpy(a,pivot_a,sizeof pivot_a); memcpy(rhs,pivot_b,sizeof pivot_b);
    if(!solve(2,0,x)||!solve(2,1,y)||y[0]!=1||y[1]!=2||memcmp(x,y,2*sizeof(double))) return 3;
    memset(a,0,4*sizeof(double));
    if(solve(2,0,x)||solve(2,1,y)) return 4;
    printf("%d systems plus pivot/singular tests; relative tap difference %.3g, residual %.3g, truth error %.3g\n",
            count,worst_diff,worst_res,worst_truth);
    return 0;
}
