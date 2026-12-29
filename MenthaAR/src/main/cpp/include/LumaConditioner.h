#pragma once
#include "mcv/imgproc.h"
#include <algorithm>
#include <cstdint>
#include <vector>

namespace ORB_SLAM2 {
// Operates on the private half-resolution frame. Never writes into the IPC slot.
class LumaConditioner {
    std::vector<uint16_t> rows;

    void smooth(mcv::Mat& dst) {
        const int w=dst.cols, h=dst.rows;
        rows.resize(size_t(5)*w);
        auto line = [&](int y) {
            return rows.data() + size_t(std::max(0,std::min(h-1,y)) % 5)*w;
        };
        for (int y=0; y<h+2; ++y) {
            if (y<h) {
                const auto* src=dst.ptr<uint8_t>(y);
                auto* t=line(y);
                t[0]=11*src[0]+4*src[1]+src[2];
                t[1]=5*src[0]+6*src[1]+4*src[2]+src[3];
                for (int x=2; x<w-2; ++x)
                    t[x]=src[x-2]+4*src[x-1]+6*src[x]+4*src[x+1]+src[x+2];
                t[w-2]=src[w-4]+4*src[w-3]+6*src[w-2]+5*src[w-1];
                t[w-1]=src[w-3]+4*src[w-2]+11*src[w-1];
            }
            if (y<2) continue;
            const auto *a=line(y-4), *b=line(y-3), *c=line(y-2), *d=line(y-1), *e=line(y);
            auto* out=dst.ptr<uint8_t>(y-2);
            for (int x=0; x<w; ++x)
                out[x]=(a[x]+4*b[x]+6*c[x]+4*d[x]+e[x]+128)>>8;
        }
    }

public:
    void resize(mcv::Resizer& resizer, const mcv::Mat& src, mcv::Mat& dst) {
        const int w=src.cols, h=src.rows;
        bool noisy=false;
        if (w>=64 && h>=64 && w==2*dst.cols && h==2*dst.rows) {
            // Count mixed second differences instead of sorting for the median.
            int count=0, rough=0, bright=0;
            for (int y=2; y<h-1; y+=16) {
                const auto *p=src.ptr<uint8_t>(y), *q=src.ptr<uint8_t>(y+1);
                for (int x=2; x<w-1; x+=16) {
                    ++count;
                    rough += std::abs(p[x]+q[x+1]-p[x+1]-q[x]) >= 8;
                    bright += p[x]>=136;
                }
            }
            noisy = 2*rough >= count;
            if (!noisy && bright <= count/100) {
                int hist[256]={}, samples=0;
                for (int y=2;y<h;y+=4) {
                    const auto* p=src.ptr<uint8_t>(y);
                    for (int x=2;x<w;x+=4) { ++hist[p[x]]; ++samples; }
                }
                int lo=0, hi=255, tail=samples/100;
                while (tail>=hist[lo]) tail-=hist[lo++];
                tail=samples/100;
                while (tail>=hist[hi]) tail-=hist[hi--];
                const int span=hi-lo;
                if (hi<136 && span>=8) {
                    // Map before averaging. Clipping and rounding do not commute.
                    const int gain=std::min(768,(192*256+span/2)/span);
                    uint8_t lut[256];
                    for (int i=0;i<256;++i)
                        lut[i]=std::max(0,std::min(255,32+(((i-lo)*gain+128)>>8)));
                    for (int y=0;y<h;y+=2) {
                        const uint8_t* __restrict a=src.ptr<uint8_t>(y);
                        const uint8_t* __restrict b=src.ptr<uint8_t>(y+1);
                        uint8_t* __restrict out=dst.ptr<uint8_t>(y/2);
                        int x=0;
                        // Four 2x2 blocks per step; integer sums stay bit-identical.
                        for (;x+8<=w;x+=8) {
                            const int s0=lut[a[x]]+lut[a[x+1]]+lut[b[x]]+lut[b[x+1]];
                            const int s1=lut[a[x+2]]+lut[a[x+3]]+lut[b[x+2]]+lut[b[x+3]];
                            const int s2=lut[a[x+4]]+lut[a[x+5]]+lut[b[x+4]]+lut[b[x+5]];
                            const int s3=lut[a[x+6]]+lut[a[x+7]]+lut[b[x+6]]+lut[b[x+7]];
                            out[x/2]=(s0+2)>>2; out[x/2+1]=(s1+2)>>2;
                            out[x/2+2]=(s2+2)>>2; out[x/2+3]=(s3+2)>>2;
                        }
                        for (;x<w;x+=2)
                            out[x/2]=(lut[a[x]]+lut[a[x+1]]+lut[b[x]]+lut[b[x+1]]+2)>>2;
                    }
                    return;
                }
            }
        }
        resizer.Linear8u(src.data,src.step,w,h,dst.data,dst.step,dst.cols,dst.rows);
        if (noisy) smooth(dst);
    }
};
}
