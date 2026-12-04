#include <math.h>
#include <stdint.h>

#define MAXCHANNELS 8
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

extern __shared__ float reductionTemp[];

__device__ __constant__ double phaseIncrement_NCO_rad[MAXCHANNELS];
__device__ __constant__ int16_t decimationRates[2]; // [0]: rf2if, [1]: if2bb

#ifdef RX_CUDA_DEBUG
__device__ uint32_t rxDebugCounters[16];

__device__ inline void rx_debug_count(uint32_t index)
{
    atomicAdd(&rxDebugCounters[index], 1);
}

__device__ inline void rx_debug_finish_output(
    uint32_t writeCounter,
    uint32_t zeroCounter,
    uint32_t nanCounter,
    float iValue,
    float qValue)
{
    rx_debug_count(writeCounter);
    if (iValue == 0.0f && qValue == 0.0f) {
        rx_debug_count(zeroCounter);
    }
    if (!isfinite(iValue) || !isfinite(qValue)) {
        rx_debug_count(nanCounter);
    }
}
#else
__device__ inline void rx_debug_count(uint32_t)
{
}

__device__ inline void rx_debug_finish_output(
    uint32_t,
    uint32_t,
    uint32_t,
    float,
    float)
{
}
#endif

__device__ inline void reduce_channel(
    float *itemp,
    float *qtemp,
    uint32_t iThreadLin,
    uint32_t nThreadsInChannel)
{
    int32_t s = (int32_t)nThreadsInChannel;
    int32_t rem = s % 2;
    while (s > 0 && rem == 0) {
        s /= 2;
        if (threadIdx.x < s) {
            itemp[iThreadLin] += itemp[iThreadLin + s];
            qtemp[iThreadLin] += qtemp[iThreadLin + s];
        }
        rem = s % 2;
        __syncthreads();
    }

    rem = s % 5;
    while (s > 0 && rem == 0) {
        s /= 5;
        if (threadIdx.x < s) {
            itemp[iThreadLin] = itemp[iThreadLin] + itemp[iThreadLin + s] +
                itemp[iThreadLin + 2 * s] +
                itemp[iThreadLin + 3 * s] +
                itemp[iThreadLin + 4 * s];
            qtemp[iThreadLin] = qtemp[iThreadLin] + qtemp[iThreadLin + s] +
                qtemp[iThreadLin + 2 * s] +
                qtemp[iThreadLin + 3 * s] +
                qtemp[iThreadLin + 4 * s];
        }
        rem = s % 5;
        __syncthreads();
    }

    if (threadIdx.x == 0) {
        for (int32_t i = 1; i < s; ++i) {
            itemp[iThreadLin] += itemp[iThreadLin + i];
            qtemp[iThreadLin] += qtemp[iThreadLin + i];
        }
    }
    __syncthreads();
}

__device__ inline void reduce_channel_balanced(
    float *itemp,
    float *qtemp,
    uint32_t iThreadLin,
    uint32_t nThreadsInChannel)
{
    int32_t active = (int32_t)nThreadsInChannel;
    while (active > 1) {
        const int32_t half = (active + 1) / 2;
        if (threadIdx.x < active - half) {
            itemp[iThreadLin] += itemp[iThreadLin + half];
            qtemp[iThreadLin] += qtemp[iThreadLin + half];
        }
        __syncthreads();
        active = half;
    }
}

// IF -> BB FIR filtering and decimation.
__global__ void multiply_and_add(
    const float *__restrict__ samples,
    float *__restrict__ odata,
    const float *__restrict__ filter,
    uint32_t nSamples_if)
{
    const uint32_t nThreadsInBlock = blockDim.x * blockDim.y;
    float *itemp = reductionTemp;
    float *qtemp = reductionTemp + nThreadsInBlock;

    const uint32_t iFilterPair = threadIdx.x;
    const uint32_t iChannel = threadIdx.y;
    const uint32_t nFilterPairs = blockDim.x;
    const uint32_t nChannels = blockDim.y;
    const uint32_t iSampleBB = blockIdx.x;
    const uint32_t iAntenna = blockIdx.y;
    const uint32_t nSamplesBB = gridDim.x;

    const uint32_t iThreadLin =
        iFilterPair + iChannel * nFilterPairs;

    if (threadIdx.x == 0 && threadIdx.y == 0 &&
        blockIdx.x == 0 && blockIdx.y == 0) {
        rx_debug_count(6);
    }

    const uint32_t decimationRate = decimationRates[1];
    const uint32_t offset = nFilterPairs - decimationRate / 2;
    const uint32_t iSampleIF =
        iSampleBB * decimationRate + iFilterPair * 2;

    if (iSampleIF >= offset) {
        const uint32_t sampleIndex = iSampleIF - offset;
        const uint64_t inputBase =
            ((uint64_t)iAntenna * (uint64_t)nChannels + iChannel) *
            (uint64_t)nSamples_if * 2;
        const uint64_t inputIndex =
            inputBase + ((uint64_t)sampleIndex << 1);
        const uint32_t filterIndex =
            4 * (iFilterPair + iChannel * nFilterPairs);

        // The host derives this output count from the full filter length, so
        // each launched tap pair fits in the source sample window.
        const float i0Value = samples[inputIndex];
        const float q0Value = samples[inputIndex + 1];
        const float i1Value = samples[inputIndex + 2];
        const float q1Value = samples[inputIndex + 3];

        const float p0re = filter[filterIndex];
        const float p0im = filter[filterIndex + 1];
        const float p1re = filter[filterIndex + 2];
        const float p1im = filter[filterIndex + 3];

        itemp[iThreadLin] =
            p0re * i0Value - p0im * q0Value +
            p1re * i1Value - p1im * q1Value;
        qtemp[iThreadLin] =
            p0re * q0Value + p0im * i0Value +
            p1re * q1Value + p1im * i1Value;
    } else {
        itemp[iThreadLin] = 0.0f;
        qtemp[iThreadLin] = 0.0f;
    }
    __syncthreads();

    reduce_channel_balanced(itemp, qtemp, iThreadLin, nFilterPairs);

    if (iFilterPair == 0) {
        const uint64_t outputIndex =
            (uint64_t)iSampleBB * 2 +
            (uint64_t)iChannel * (uint64_t)nSamplesBB * 2 +
            (uint64_t)iAntenna * (uint64_t)nChannels *
                (uint64_t)nSamplesBB * 2;
        odata[outputIndex] = itemp[iThreadLin];
        odata[outputIndex + 1] = qtemp[iThreadLin];
        rx_debug_finish_output(
            7, 8, 9,
            itemp[iThreadLin], qtemp[iThreadLin]);
    }
}

// RF -> IF NCO mixing, FIR filtering, and decimation.
__global__ void multiply_mix_add(
    const int16_t *__restrict__ samples,
    float *__restrict__ odata,
    const float *__restrict__ filter,
    uint32_t nSamples_rf)
{
    const uint32_t nThreadsInBlock = blockDim.x * blockDim.y;
    float *itemp = reductionTemp;
    float *qtemp = reductionTemp + nThreadsInBlock;

    const uint32_t iFilterPair = threadIdx.x;
    const uint32_t iChannel = threadIdx.y;
    const uint32_t nFilterPairs = blockDim.x;
    const uint32_t nChannels = blockDim.y;
    const uint32_t iSampleIF = blockIdx.x;
    const uint32_t iAntenna = blockIdx.y;
    const uint32_t nSamplesIF = gridDim.x;

    const uint32_t iThreadLin =
        iFilterPair + iChannel * nFilterPairs;

    const uint32_t decimationRate = decimationRates[0];
    if (threadIdx.x == 0 && threadIdx.y == 0 &&
        blockIdx.x == 0 && blockIdx.y == 0) {
        rx_debug_count(0);
    }
    const uint32_t offset = nFilterPairs - decimationRate / 2;
    const uint32_t iSampleRF =
        iSampleIF * decimationRate + iFilterPair * 2;

    if (iSampleRF >= offset) {
        const uint32_t sampleIndex = iSampleRF - offset;
        const uint64_t inputBase =
            (uint64_t)iAntenna * (uint64_t)nSamples_rf * 2;
        const uint64_t inputIndex =
            inputBase + ((uint64_t)sampleIndex << 1);

        const float phi0 = (float)fmod(
            phaseIncrement_NCO_rad[iChannel] * (double)iSampleRF,
            2.0 * M_PI);
        const float phi1 = (float)fmod(
            phaseIncrement_NCO_rad[iChannel] * (double)(iSampleRF + 1),
            2.0 * M_PI);
        const float mc0 = (float)cos(phi0);
        const float ms0 = (float)sin(phi0);
        const float mc1 = (float)cos(phi1);
        const float ms1 = (float)sin(phi1);

        const float i0 = (float)samples[inputIndex];
        const float q0 = (float)samples[inputIndex + 1];
        const float i1 = (float)samples[inputIndex + 2];
        const float q1 = (float)samples[inputIndex + 3];

        const uint32_t filterIndex =
            4 * (iFilterPair + iChannel * nFilterPairs);
        const float p0re = filter[filterIndex];
        const float p0im = filter[filterIndex + 1];
        const float p1re = filter[filterIndex + 2];
        const float p1im = filter[filterIndex + 3];

        itemp[iThreadLin] =
            p0re * i0 * mc0 - p0im * q0 * ms0 +
            p1re * i1 * mc1 - p1im * q1 * ms1;
        qtemp[iThreadLin] =
            p0re * q0 * mc0 + p0im * i0 * ms0 +
            p1re * q1 * mc1 + p1im * i1 * ms1;
    } else {
        itemp[iThreadLin] = 0.0f;
        qtemp[iThreadLin] = 0.0f;
    }
    __syncthreads();

    reduce_channel(itemp, qtemp, iThreadLin, nFilterPairs);

    if (iFilterPair == 0) {
        const uint64_t outputIndex =
            (uint64_t)iSampleIF * 2 +
            (uint64_t)iChannel * (uint64_t)nSamplesIF * 2 +
            (uint64_t)iAntenna * (uint64_t)nChannels *
                (uint64_t)nSamplesIF * 2;
        odata[outputIndex] = itemp[iThreadLin];
        odata[outputIndex + 1] = qtemp[iThreadLin];
        rx_debug_finish_output(
            1, 2, 3,
            itemp[iThreadLin], qtemp[iThreadLin]);
    }
}

// Convolve IF samples with the chirp-correction function.
__global__ void unchirp_if(
    const float *__restrict__ samples,
    float *__restrict__ odata,
    const float *__restrict__ chirp)
{
    const uint32_t nThreadsInBlock = blockDim.x * blockDim.y;
    float *itemp = reductionTemp;
    float *qtemp = reductionTemp + nThreadsInBlock;

    const uint32_t iChirpPair = threadIdx.x;
    const uint32_t iChannel = threadIdx.y;
    const uint32_t nChirpPairs = blockDim.x;
    const uint32_t nChannels = blockDim.y;
    const uint32_t iSampleIF = blockIdx.x;
    const uint32_t iAntenna = blockIdx.y;
    const uint32_t nSamplesIF = gridDim.x;

    const uint32_t iThreadLin =
        iChirpPair + iChannel * nChirpPairs;

    if (threadIdx.x == 0 && threadIdx.y == 0 &&
        blockIdx.x == 0 && blockIdx.y == 0) {
        rx_debug_count(10);
    }

    // Support a pair-unrolled chirp while preserving the existing
    // blockDim.x == chirp_length launch convention.
    const int64_t chirpInputStart =
        (int64_t)iSampleIF - (int64_t)nChirpPairs / 2;
    const int64_t chirpInputIndex =
        chirpInputStart + (int64_t)iChirpPair;

    if (chirpInputIndex >= 0 &&
        chirpInputIndex < (int64_t)nSamplesIF) {
        const uint64_t inputBase =
            ((uint64_t)iAntenna * (uint64_t)nChannels + iChannel) *
            (uint64_t)nSamplesIF * 2;
        const uint64_t inputIndex =
            inputBase + ((uint64_t)chirpInputIndex << 1);
        const float i0 = samples[inputIndex];
        const float q0 = samples[inputIndex + 1];

        const uint32_t chirpIndex = 2 * iChirpPair;
        const float p0re = chirp[chirpIndex];
        const float p0im = chirp[chirpIndex + 1];

        itemp[iThreadLin] = p0re * i0 - p0im * q0;
        qtemp[iThreadLin] = p0re * q0 + p0im * i0;
    } else {
        itemp[iThreadLin] = 0.0f;
        qtemp[iThreadLin] = 0.0f;
    }
    __syncthreads();

    reduce_channel(itemp, qtemp, iThreadLin, nChirpPairs);

    if (iChirpPair == 0) {
        const uint64_t outputIndex =
            (uint64_t)iSampleIF * 2 +
            (uint64_t)iChannel * (uint64_t)nSamplesIF * 2 +
            (uint64_t)iAntenna * (uint64_t)nChannels *
                (uint64_t)nSamplesIF * 2;
        odata[outputIndex] = itemp[iThreadLin];
        odata[outputIndex + 1] = qtemp[iThreadLin];
        rx_debug_finish_output(
            11, 12, 13,
            itemp[iThreadLin], qtemp[iThreadLin]);
    }
}
