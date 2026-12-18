#include <windows.h>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <io.h>
#include <share.h>
#include "tracker.h"

static bool readPoint(Tracker& tracker, FILE* csv, const char* label,
                      double ex, double ey, double ez) {
    tracker.move(ex, ey, ez, false, false);
    printf("TARGET %s present=%d valid=%d\n", label,
           tracker.targetPresent(), tracker.targetLocationValid());
    NullStartTrigger start;
    IntervalTrigger next(0.1);
    AverageFilter filter;
    MeasureCfg config(100, &filter, &start, &next);
    tracker.setMeasureEventRate(1);
    tracker.startMeasurePoint(&config);
    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        MeasurePointData* data = tracker.readMeasurePointData();
        if (!data) { ok = false; break; }
        const double az = data->azimuth(), ze = data->zenith(), d = data->distance();
        const double x = d * sin(ze) * cos(az), y = d * sin(ze) * sin(az), z = d * cos(ze);
        const double err = sqrt((x-ex)*(x-ex) + (y-ey)*(y-ey) + (z-ez)*(z-ez));
        const int status = data->status();
        const bool pass = status == MeasurePointData::DATA_ACCURATE &&
                          std::isfinite(err) && err < 1e-6;
        printf("READ %s %d status=%d az=%.12f ze=%.12f d=%.12f xyz=(%.9f,%.9f,%.9f) error_m=%.12g %s\n",
               label, i+1, status, az, ze, d, x, y, z, err, pass ? "PASS" : "FAIL");
        if (csv) { fprintf(csv, "%s,%d,%d,%.12f,%.12f,%.12f,%.12f,%.12f,%.12f,%.12g,%s\n",
            label,i+1,status,az,ze,d,x,y,z,err,pass ? "PASS" : "FAIL"); fflush(csv); }
        delete data;
        ok = ok && pass;
    }
    tracker.stopMeasurePoint();
    return ok;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    printf("MAIN_ENTERED pid=%lu\n", GetCurrentProcessId());
    char exe[MAX_PATH]{};
    const DWORD pathLength = GetModuleFileNameA(NULL, exe, MAX_PATH);
    if (pathLength == 0 || pathLength >= MAX_PATH) {
        fprintf(stderr, "Cannot resolve executable directory\n");
        return 1;
    }
    char* slash = strrchr(exe, '\\');
    if (slash == nullptr) {
        fprintf(stderr, "Cannot resolve executable directory\n");
        return 1;
    }
    *slash = 0;
    if (!SetCurrentDirectoryA(exe)) {
        fprintf(stderr, "Cannot set working directory (%lu)\n", GetLastError());
        return 1;
    }
    FILE* log = _fsopen("api-verification.log", "w", _SH_DENYNO);
    if (!log || _dup2(_fileno(log), _fileno(stdout)) != 0) {
        if (log) fclose(log);
        fprintf(stderr, "Cannot open/redirect api-verification.log\n");
        return 1;
    }
    fclose(log);
    bool originalOnly = argc > 1 && strcmp(argv[1], "--original-only") == 0;
    bool verify = originalOnly || (argc > 1 && strcmp(argv[1], "--verify") == 0);
    printf("Project demo using FARO C++ SDK 5.2.0.1\nPID %lu\nWORKDIR %s\nMODE %s\n",
           GetCurrentProcessId(), exe, originalOnly ? "original-only" : verify ? "verify" : "gui");
    try {
        printf("TRACKER_CONSTRUCT_BEGIN\n");
        Tracker tracker((char*)"TrackerKeystoneSim");
        printf("TRACKER_CONSTRUCT_OK\n");
        tracker.setBlocking(true);
        printf("CONNECT_BEGIN\n");
        tracker.connect((char*)"128.128.128.100", (char*)"user", (char*)"");
        printf("CONNECTED %d\n", tracker.connected());
        if(!originalOnly) {
            printf("SIMULATOR_API_BEGIN\n");
            tracker.startApplicationFrame((char*)"SimulatorAPI", (char*)"");
            printf("SIMULATOR_API_STARTED\n");
        } else printf("GUI_SKIPPED: SimulatorAPI not requested; JAR provenance not checked\n");
        if (verify) {
            printf("INITIALIZE_BEGIN\n");
            tracker.initialize();
            printf("INITIALIZE_OK\n");
            tracker.changeMotorState(true);
            printf("MOTORS_ON\n");
            tracker.changeTrackingState(true);
            printf("TRACKING_ON\n");
            ADMOnly adm; tracker.changeDistanceMeasureMode(&adm);
            printf("ADM_MODE\n");
            FILE* csv = nullptr; fopen_s(&csv,"api-measurements.csv","w");
            if(csv)fprintf(csv,"point,sample,status,azimuth_rad,zenith_rad,distance_m,x_m,y_m,z_m,error_m,result\n");
            bool p1 = readPoint(tracker,csv,"P1",1,1,0);
            bool p2 = readPoint(tracker,csv,"P2",2,1,0);
            if(csv)fclose(csv);
            printf("VERIFICATION_%s\n",p1 && p2 ? "PASS" : "FAIL");
            if(originalOnly) { tracker.disconnect(); return p1 && p2 ? 0 : 1; }
        }
        printf("READY: simulator UI remains open. Use the tabs to change the model.\n");
        while (tracker.connected()) {
            Sleep(500);
            if (GetFileAttributesA("read.request") != INVALID_FILE_ATTRIBUTES) {
                DeleteFileA("read.request");
                NullStartTrigger start; IntervalTrigger next(0.1); AverageFilter filter;
                MeasureCfg cfg(100,&filter,&start,&next);
                tracker.setMeasureEventRate(1); tracker.startMeasurePoint(&cfg);
                MeasurePointData* data=tracker.readMeasurePointData();
                if(data) { printf("LIVE_READ status=%d az=%.12f ze=%.12f d=%.12f\n",data->status(),data->azimuth(),data->zenith(),data->distance()); delete data; }
                tracker.stopMeasurePoint();
            }
        }
    } catch(TrackerException* e) {
        char* text=e->getText(); printf("TRACKER_EXCEPTION %s\n",text);trackerDeleteString(text);delete e;return 2;
    } catch(SMXException* e) {
        char text[1024]={0};e->getMsg(text,1024);printf("SMX_EXCEPTION %s\n",text);delete e;return 3;
    } catch(...) { printf("UNEXPECTED_EXCEPTION\n"); return 4; }
    return 0;
}
