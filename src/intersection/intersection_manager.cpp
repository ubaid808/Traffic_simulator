// intersection_manager.cpp - the process of Module 1: Intersection Core.
// Owner: Ubaid Ullah (242736)
//
// Main thread:  traffic-light phases. It sleeps in sigsuspend() and is woken by
//               SIGALRM (phase over), SIGUSR1 (event from another thread),
//               SIGCHLD and SIGINT. Handlers only set flags.
// IPC thread:   vehicle_gen pipe, the two incoming FIFOs and the control pipe.
// Others:       four lane threads and the statistics logger (controller class).
#include "intersection_controller.h"
#include "logger.h"
#include "process_manager.h"
#include "simulation_clock.h"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <unistd.h>

static volatile sig_atomic_t sawInt, sawChild, sawAlarm;
static void onSignal(int sig)
{
    if (sig == SIGALRM) sawAlarm++;
    else if (sig == SIGCHLD) sawChild = 1;
    else if (sig == SIGINT || sig == SIGTERM) sawInt = 1;
    // SIGUSR1 and SIGRTMIN only have to interrupt sigsuspend().
}

struct Manager {
    StatusPipe out{STDOUT_FILENO, "intersection"};
    IntersectionController ctl{out};
    FifoWriter state{TSIM_FIFO_M1_STATE};
    pthread_t mainThread = pthread_self();
    int stop = 0;                       // __atomic
    int genPid = -1;                    // __atomic, read by the main thread for waitpid
    int genDied = 0;                    // __atomic, set by the main thread
    int begun = 0;                      // __atomic

    // used by the IPC thread only
    ChildProcess gen;
    double rate = 20;
    unsigned seed = 0;
    int firstId = 1, restarts = 0;
    int cmdFd = -1, pedFd = -1;

    void startGenerator()
    {
        std::string err;
        if (!spawnProcess("vehicle_gen", {format("%g", rate), format("%u", seed ? seed + restarts : 0),
                                          format("%d", firstId)}, false, gen, err)) {
            logEvent("PROCESS_ERROR", "%s", err.c_str());
            out.event("ERROR", err);
            return;
        }
        flag_set(&genPid, (int)gen.pid);
        logEvent("PROCESS_START", "vehicle_gen pid %d", (int)gen.pid);
        out.stat(format("genpid=%d", (int)gen.pid));
    }

    void control(const std::string &line)
    {
        auto w = split(line, ' ');
        if (w.empty()) return;
        if (w[0] == "SET" && w.size() == 3) {
            if (w[1] == "seed") seed = (unsigned)atoi(w[2].c_str());
            if (w[1] == "veh_rate") {
                rate = atof(w[2].c_str());
                if (gen.in >= 0) writeAll(gen.in, format(FMT_RATE, rate));
            }
            ctl.setConfig(w[1], w[2]);
        } else if (w[0] == "BEGIN") {
            startGenerator();
            flag_set(&begun, 1);
        } else if (w[0] == "ADD" && w.size() == 3) {          // ADD <lane> <type>: manual vehicle
            Vehicle v;
            v.lane = laneFromName(w[1]);
            v.type = atoi(w[2].c_str());
            v.id = 800000 + firstManual++;
            v.tArrive = simclk_now();
            if (v.lane >= 0 && v.type >= VT_MOTORCYCLE && v.type <= VT_BUS) ctl.vehicleArrived(v);
            else logEvent("IPC_ERROR", "bad control line: %s", line.c_str());
        } else if (w[0] == "EMV" && w.size() == 2) {          // emergency vehicle without priority
            int lane = laneFromName(w[1]);
            if (lane >= 0) ctl.addEmergency(lane, false);
        } else if (w[0] == "REPORT" && w.size() == 2) {
            ctl.report(w[1]);
        } else if (w[0] != "CLOCK") {                         // CLOCK: only wake up and re-arm
            logEvent("IPC_ERROR", "unknown control line: %s", line.c_str());
        }
        pthread_kill(mainThread, SIGUSR1);
    }
    int firstManual = 0;

    void vehicleLine(const std::string &line)
    {
        VehMsg m;
        if (!parseVeh(line, m)) { logEvent("IPC_ERROR", "malformed vehicle message: %s", line.c_str()); return; }
        Vehicle v;
        v.id = m.id;
        v.lane = m.lane;
        v.tArrive = v.tDetect = m.time;
        // The VEH message has no type field, so the type follows from the id:
        // 25 % motorcycles, 60 % cars, 15 % buses.
        unsigned h = (unsigned)m.id * 2654435761u >> 16;
        v.type = h % 100 < 25 ? VT_MOTORCYCLE : h % 100 < 85 ? VT_CAR : VT_BUS;
        firstId = m.id + 1;
        ctl.vehicleArrived(v);
    }

    void fifoLine(const std::string &line)
    {
        CmdMsg c;
        PedMsg p;
        if (line.compare(0, 4, "CMD ") == 0 && parseCmd(line, c)) {
            switch (c.kind) {
            case CmdMsg::Offset:  ctl.setOffset(c.junction, c.value); break;
            case CmdMsg::Cycle:   ctl.setCycle(c.value); break;
            case CmdMsg::Preempt: ctl.addEmergency(c.lane, true); break;
            case CmdMsg::Cancel:  ctl.cancelEmergency(); break;
            }
        } else if (line == "ACK PEDCLEAR") {
            ctl.pedAck();
        } else if (parsePed(line, p)) {
            ctl.pedRequest(p.side, p.count);
        } else {
            logEvent("IPC_ERROR", "malformed FIFO message ignored: %s", line.c_str());
            out.event("WARNING", "malformed FIFO message ignored");
        }
    }

    static void *ipcEntry(void *arg)
    {
        pthread_setname_np(pthread_self(), "ipc_reader");
        static_cast<Manager *>(arg)->ipcLoop();
        return nullptr;
    }

    void ipcLoop()
    {
        LineReader genR, cmdR, pedR, ctlR;
        while (!flag_get(&stop)) {
            int ms = ctl.pollArrivals(simclk_now());
            struct pollfd p[4] = {{STDIN_FILENO, POLLIN, 0}, {cmdFd, POLLIN, 0}, {pedFd, POLLIN, 0},
                                  {gen.out, POLLIN, 0}};
            if (poll(p, 4, std::max(1, ms)) < 0 && errno != EINTR) {
                logEvent("IPC_ERROR", "poll: %s", strerror(errno));
                break;
            }
            std::vector<std::string> lines;
            if (p[0].revents) {
                bool open = ctlR.read(STDIN_FILENO, lines);
                for (auto &l : lines) control(l);
                if (!open) { kill(getpid(), SIGINT); break; }  // the main application is gone
            }
            lines.clear();
            if (p[1].revents) cmdR.read(cmdFd, lines);
            if (p[2].revents) pedR.read(pedFd, lines);
            for (auto &l : lines) fifoLine(l);
            lines.clear();
            if (p[3].revents && !genR.read(gen.out, lines)) closeFd(gen.out);
            for (auto &l : lines) vehicleLine(l);

            if (flag_take(&genDied)) {
                closeFd(gen.in);
                closeFd(gen.out);
                gen.pid = -1;
                if (restarts++ < 3) startGenerator();
                else out.event("ERROR", "vehicle_gen keeps crashing: automatic arrivals are off");
            }
        }
    }
};

int main()
{
    // Block first, then install handlers, so nothing is lost and all threads
    // created later inherit the blocked set.
    sigset_t all;
    sigemptyset(&all);
    for (int s : {SIGALRM, SIGUSR1, SIGCHLD, SIGINT, SIGTERM, SIGRTMIN}) sigaddset(&all, s);
    sigprocmask(SIG_BLOCK, &all, nullptr);
    for (int s : {SIGALRM, SIGUSR1, SIGCHLD, SIGINT, SIGTERM, SIGRTMIN}) installHandler(s, onSignal);
    installHandler(SIGPIPE, SIG_IGN);
    installHandler(SIGUSR2, SIG_IGN);

    logOpen("INTERSECTION");
    if (simclk_attach() < 0) { perror("intersection_manager: clock"); return 1; }
    logEvent("STARTUP", "intersection manager started, process group %d", (int)getpgrp());

    Manager m;
    std::string err;
    bool ok = fifoCreate(TSIM_FIFO_M1_STATE, err) && fifoCreate(TSIM_FIFO_M2_CMD, err) &&
              fifoCreate(TSIM_FIFO_PED_REQ, err) &&
              (m.cmdFd = fifoOpenReader(TSIM_FIFO_M2_CMD, err)) >= 0 &&
              (m.pedFd = fifoOpenReader(TSIM_FIFO_PED_REQ, err)) >= 0;
    if (!ok) {
        logEvent("IPC_ERROR", "%s", err.c_str());
        m.out.event("ERROR", err);
        return 1;
    }
    pthread_t ipc;
    int e = pthread_create(&ipc, nullptr, Manager::ipcEntry, &m);
    if (e) {
        m.out.event("ERROR", std::string("pthread_create: ") + strerror(e));
        return 1;
    }
    if (!m.ctl.startThreads(pthread_self())) sawInt = 1;
    m.out.stat(format("pid=%d ready=1", (int)getpid()));

    {
        PreemptionManager pm;
        bool running = false;
        long alarms = 0;
        while (!sawInt) {
            if (sawChild) {                                // reap outside the handler
                sawChild = 0;
                int pid = flag_get(&m.genPid);
                for (auto &x : reapChildren({(pid_t)pid})) {
                    flag_set(&m.genPid, -1);
                    logEvent("PROCESS_EXIT", "vehicle_gen pid %d %s", (int)x.pid, x.text().c_str());
                    if (!x.clean()) {
                        m.out.event("WARNING", "vehicle_gen " + x.text() + ", restarting it");
                        flag_set(&m.genDied, 1);
                    }
                }
            }
            if (flag_get(&m.begun)) {
                double now = simclk_now();
                if (!running) { m.ctl.begin(now); running = true; }
                StateMsg msg;
                if (m.ctl.step(now, pm, msg)) m.state.send(formatState(msg));
            }
            if (sawAlarm - alarms >= 50) {
                alarms = sawAlarm;
                m.out.stat(format("alarms=%ld", alarms));
            }
            pm.wait();
        }
    }
    // ---- clean shutdown ----
    logEvent("SHUTDOWN", "stopping threads and vehicle_gen");
    flag_set(&m.stop, 1);
    pthread_join(ipc, nullptr);
    m.gen.pid = flag_get(&m.genPid);
    ExitInfo x;
    if (m.gen.pid > 0) {
        stopChild(m.gen, SIGTERM, 1000, &x);
        logEvent("PROCESS_EXIT", "vehicle_gen pid %d %s", (int)x.pid, x.text().c_str());
    }
    closeFd(m.gen.in);
    closeFd(m.gen.out);
    m.ctl.stopThreads();
    m.state.close();
    closeFd(m.cmdFd);
    closeFd(m.pedFd);
    fifoRemove(TSIM_FIFO_M1_STATE);                        // each writer removes its FIFO
    logEvent("SHUTDOWN", "intersection manager finished");
    logClose();
    simclk_destroy();
    return 0;
}
