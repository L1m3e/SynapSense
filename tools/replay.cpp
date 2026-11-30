/*
 * Replays recorded CSV files (from tools/record.py) through exactly the same
 * detector code that runs on the board. Built and run by tools/analyze.py.
 *
 *   replay [--trace] file.csv [file.csv ...]
 */
#include <cstdio>
#include <cstring>

#include "offline_pipeline.h"

using namespace synapsense;

namespace {

struct Summary {
    unsigned hops = 0;
    unsigned maxScore = 0;
    unsigned strongHops = 0;
    DetectorState maxState = DetectorState::Monitoring;
    unsigned alerts = 0;
    float firstAlertS = -1.0f;
    float maxAccelBandG = 0.0f;
    float maxGyroBandDps = 0.0f;
    unsigned saturatedSamples = 0;
};

int stageRank(DetectorState state) {
    switch (state) {
        case DetectorState::Suspect:  return 1;
        case DetectorState::PreAlert: return 2;
        case DetectorState::Alert:    return 3;
        default:                      return 0;
    }
}

bool replayFile(const char *path, bool trace) {
    FILE *file = fopen(path, "r");
    if (file == nullptr) {
        fprintf(stderr, "cannot open %s\n", path);
        return false;
    }
    static OfflinePipeline pipeline;
    pipeline = OfflinePipeline();
    Summary summary;
    char line[160];
    unsigned long sampleIndex = 0;

    if (trace) {
        printf("# %s\n# time_s state score aBand_g aRatio gBand_dps gRatio rhythm active peak_Hz tonicRatio\n", path);
    }
    while (fgets(line, sizeof(line), file) != nullptr) {
        long seq;
        int v[6];
        if (sscanf(line, "%ld,%d,%d,%d,%d,%d,%d", &seq, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 7) {
            continue;  // header or damaged line
        }
        RawSample sample{};
        for (int axis = 0; axis < 3; axis++) {
            sample.accel[axis] = static_cast<int16_t>(v[axis]);
            sample.gyro[axis] = static_cast<int16_t>(v[3 + axis]);
        }
        sampleIndex++;
        if (!pipeline.push(sample)) {
            continue;
        }
        const WindowFeatures &f = pipeline.features();
        const DetectorOutput &o = pipeline.output();
        const float time = static_cast<float>(sampleIndex) / config::kSampleRateHz;
        summary.hops++;
        if (o.score > summary.maxScore) summary.maxScore = o.score;
        if (o.score >= config::kTriggerScore) summary.strongHops++;
        if (stageRank(o.state) > stageRank(summary.maxState)) summary.maxState = o.state;
        if (o.stateChanged && o.state == DetectorState::Alert && o.previousState != DetectorState::Recovery) {
            summary.alerts++;
            if (summary.firstAlertS < 0.0f) summary.firstAlertS = time;
        }
        if (f.accelBandRmsG > summary.maxAccelBandG) summary.maxAccelBandG = f.accelBandRmsG;
        if (f.gyroBandRmsDps > summary.maxGyroBandDps) summary.maxGyroBandDps = f.gyroBandRmsDps;
        summary.saturatedSamples += f.saturatedSamples;
        if (trace) {
            printf("%6.1f %-10s %3u %5.2f %4.2f %6.1f %4.2f %4.2f %4.2f %4.1f %4.2f\n", time, stateName(o.state),
                   o.score, f.accelBandRmsG, f.accelBandRatio, f.gyroBandRmsDps, f.gyroBandRatio, f.rhythmicity,
                   f.activeFraction, f.clonicPeakHz, f.accelTonicRatio);
        }
    }
    fclose(file);

    const char *name = strrchr(path, '/');
    name = name != nullptr ? name + 1 : path;
    char alertText[24] = "-";
    if (summary.firstAlertS >= 0.0f) {
        snprintf(alertText, sizeof(alertText), "%.0f s", summary.firstAlertS);
    }
    printf("%-34s %5.0f s  maxScore %3u  strong %3u/%-3u  reached %-10s  alerts %u (first at %s)  "
           "peak band %.2f g / %.0f dps%s\n",
           name, sampleIndex / config::kSampleRateHz, summary.maxScore, summary.strongHops, summary.hops,
           stateName(summary.maxState), summary.alerts, alertText, summary.maxAccelBandG,
           summary.maxGyroBandDps, summary.saturatedSamples > 0 ? "  [sensor clipped]" : "");
    return true;
}

}  // namespace

int main(int argc, char **argv) {
    bool trace = false;
    bool ok = true;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--trace") == 0) {
            trace = true;
        }
    }
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--trace") != 0) {
            ok = replayFile(argv[i], trace) && ok;
        }
    }
    return ok ? 0 : 1;
}
