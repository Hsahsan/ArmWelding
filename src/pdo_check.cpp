// Shared verified bus setup: no-enable communication test or bounded PP trial.
// Reference: LC-E manual sections 6.1, 6.3, 6.4.2 and SOEM v2.0.0 simple_ng.
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <signal.h>
#include <pthread.h>
#include <sched.h>
#include <time.h>
#include "soem/soem.h"
#include "sdo_trace.h"
#include "lc10e_esi.h"
#include "pdo_iomap.h"
#include "motion_trial.h"
#include "brake_output.h"
#include "drive_recovery.h"
#include "weld_output.h"
#include "start_controller.h"
#include "profile_sdo.h"
#include "pdo_torque.h"
#include <fcntl.h>
#include <unistd.h>
#include <string>
#include <sstream>

namespace {
constexpr int64_t period_ns = 4000000; // 4ms: lebih toleran untuk kernel non-RT.
constexpr int test_cycles = 5000;

void errors(ecx_contextt *ctx)
{
    while (ecx_iserror(ctx)) printf("SOEM: %s", ecx_elist2string(ctx));
}

template<typename T>
bool read_sdo(ecx_contextt *ctx, uint16_t slave, uint16_t index, uint8_t sub, T &value)
{
    int size = sizeof(value);
    begin_sdo_trace(index, sub, sizeof(value));
    const int wkc = ecx_SDOread(ctx, slave, index, sub, FALSE, &size, &value, EC_TIMEOUTRXM);
    if (!finish_sdo_trace(wkc, size)) {
        printf("Slave %d: Gagal baca SDO %04X:%02X (ukuran %d, expected %zu).\n",
               slave, index, sub, size, sizeof(value));
        errors(ctx);
        return false;
    }
    return true;
}

template<typename T>
bool read_sdo(ecx_contextt *ctx, uint16_t index, uint8_t sub, T &value)
{
    return read_sdo(ctx, 1, index, sub, value);
}

void states(ecx_contextt *ctx)
{
    ecx_readstate(ctx);
    for (int i = 1; i <= ctx->slavecount; ++i)
        printf("Slave %d: state=0x%02X ALstatus=0x%04X (%s)\n", i,
               ctx->slavelist[i].state, ctx->slavelist[i].ALstatuscode,
               ec_ALstatuscode2string(ctx->slavelist[i].ALstatuscode));
    errors(ctx);
}

void request_state(ecx_contextt *ctx, uint16_t wanted, bool ack_error = false)
{
    if (ack_error) ecx_readstate(ctx);
    // Address each known slave, so the write response identifies the recipient.
    for (int i = 1; i <= ctx->slavecount; ++i) {
        const bool needs_ack = ack_error && (ctx->slavelist[i].state & EC_STATE_ERROR);
        const uint16_t cmd_state = needs_ack ? uint16_t(wanted | EC_STATE_ACK) : wanted;
        ctx->slavelist[i].state = cmd_state;
        int wkc = ecx_writestate(ctx, i);
        if (wkc <= 0) {
            osal_usleep(10000);
            wkc = ecx_writestate(ctx, i);
        }
        printf("Request slave %d addr=0x%04X -> state=0x%02X: write WKC=%d\n",
               i, ctx->slavelist[i].configadr, cmd_state, wkc);
    }
}

bool reached(ecx_contextt *ctx, int slave, uint16_t wanted, int timeout)
{
    // SOEM's return value masks out AL error bits; inspect the full cached state.
    const uint16_t actual = ecx_statecheck(ctx, slave, wanted, timeout);
    return actual == wanted && ctx->slavelist[slave].state == wanted;
}

void state_registers(ecx_contextt *ctx, int slave)
{
    const uint16_t regs[] = {ECT_REG_STADR, ECT_REG_ALCTL, ECT_REG_ALSTAT, ECT_REG_ALSTATCODE};
    const char *names[] = {"Station address", "AL control", "AL status", "AL status code"};
    for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i) {
        uint16_t value = 0;
        const int wkc = ecx_FPRD(&ctx->port, ctx->slavelist[slave].configadr,
                                  regs[i], sizeof(value), &value, EC_TIMEOUTRET);
        if (wkc > 0)
            printf("  Slave %d %s [%04X]=%04X read WKC=%d\n", slave,
                   names[i], regs[i], etohs(value), wkc);
        else
            printf("  Slave %d %s [%04X]: baca gagal, WKC=%d\n", slave, names[i], regs[i], wkc);
    }
}

bool state(ecx_contextt *ctx, uint16_t wanted, bool ack_error = false)
{
    const bool allow_ack = ack_error && (wanted == EC_STATE_PRE_OP || wanted == EC_STATE_INIT);
    request_state(ctx, wanted, allow_ack);
    bool ok = true;
    // Always wait for actual state, even when a write acknowledgement was lost.
    for (int i = 1; i <= ctx->slavecount; ++i) {
        if (!reached(ctx, i, wanted, EC_TIMEOUTSTATE)) {
            if (allow_ack && (ctx->slavelist[i].state & EC_STATE_ERROR)) {
                ctx->slavelist[i].state = uint16_t(wanted | EC_STATE_ACK);
                ecx_writestate(ctx, i);
                if (reached(ctx, i, wanted, EC_TIMEOUTSTATE)) continue;
            }
            printf("Slave %d gagal mencapai state 0x%02X; actual=0x%02X.\n",
                   i, wanted, ctx->slavelist[i].state);
            state_registers(ctx, i);
            ok = false;
        }
    }
    if (!ok) states(ctx);
    return ok;
}

// Derive offsets from the drive, not a packed struct or a particular PDO number.
// Use the active assignment unchanged: firmware may differ from the manual.
struct Layout {
    uint16_t assignment;
    uint16_t mapping = 0;
    std::vector<uint32_t> entries;
    int bytes = 0;
    int control = -1, target = -1, mode = -1, max_speed = -1;
    int status = -1, error = -1, position = -1, following_error = -1, digital_inputs = -1;
    PdoTorqueField torque;

    explicit Layout(uint16_t index) : assignment(index) {}

    bool from_esi = false;

    bool load(ecx_contextt *ctx, uint16_t slave = 1, bool verbose = true) {
        uint8_t count = 0;
        if (!read_sdo(ctx, slave, assignment, 0, count)) return false;
        if (count != 1) {
            printf("Slave %d: Assignment %04X jumlah=%u; uji mendukung satu PDO per arah.\n", slave, assignment, count);
            return false;
        }
        uint16_t wire_mapping = 0;
        if (!read_sdo(ctx, slave, assignment, 1, wire_mapping)) return false;
        mapping = etohs(wire_mapping);
        const bool is_rx = (assignment == 0x1c12);
        if (mapping < (is_rx ? 0x1600u : 0x1a00u) || mapping > (is_rx ? 0x17ffu : 0x1bffu)) {
            printf("Slave %d: Assignment %04X menunjuk PDO tidak valid: %04X.\n", slave, assignment, mapping);
            return false;
        }
        if (!read_sdo(ctx, slave, mapping, 0, count)) return false;
        if (verbose) printf("Slave %d: Assignment %04X -> PDO %04X: %u entri aktual\n", slave, assignment, mapping, count);
        if (!count || count > 32) {
            printf("Jumlah entri PDO di luar batas uji (1..32).\n");
            return false;
        }

        entries.clear();
        if (from_esi) {
            const uint16_t expected = is_rx ? lc10e_esi::rx_index : lc10e_esi::tx_index;
            const size_t expected_count = is_rx ? std::size(lc10e_esi::rx) : std::size(lc10e_esi::tx);
            if (!lc10e_esi::matches_slave(ctx, slave) || mapping != expected || count != expected_count) {
                printf("Identitas/assignment/jumlah entri tidak cocok dengan ESI; dibatalkan.\n");
                return false;
            }
            if (is_rx) entries.assign(std::begin(lc10e_esi::rx), std::end(lc10e_esi::rx));
            else entries.assign(std::begin(lc10e_esi::tx), std::end(lc10e_esi::tx));
            if (verbose) printf("  Descriptor bersumber dari LC10E V1.04.xml (fixed PDO).\n");
        } else {
            for (uint8_t i = 1; i <= count; ++i) {
                uint32_t wire = 0;
                if (!read_sdo(ctx, slave, mapping, i, wire)) return false;
                entries.push_back(etohl(wire));
            }
        }
        if (verbose) for (size_t i = 0; i < entries.size(); ++i) {
            const auto e = entries[i];
            printf("  %04X:%02zX = %08X -> %04X:%02X, %u bit\n",
                   mapping, i + 1, e, e >> 16, (e >> 8) & 0xff, e & 0xff);
        }
        return true;
    }

    bool validate() {
        const bool is_rx = (assignment == 0x1c12);
        for (size_t i = 0; i < entries.size(); ++i) {
            const uint32_t entry = entries[i];
            const uint16_t index = entry >> 16;
            const uint8_t sub = (entry >> 8) & 0xff, bits = entry & 0xff;
            if (!bits || bits % 8 || bytes + bits / 8 > 256) {
                printf("PDO %04X:%02zX: panjang/alignment tidak didukung.\n", mapping, i + 1);
                return false;
            }
            int expected_bits = 0;
            int *offset = nullptr;
            if (is_rx) {
                switch (index) {
                case 0x0000: if (!sub) expected_bits = bits; break; // Padding.
                case 0x6040: expected_bits = 16; offset = &control; break;
                case 0x607a: expected_bits = 32; offset = &target; break;
                case 0x6060: expected_bits = 8; offset = &mode; break;
                case 0x607f: expected_bits = 32; offset = &max_speed; break;
                case 0x60ff: case 0x60b1: expected_bits = 32; break; // Zero velocity.
                case 0x6071: case 0x60b2: case 0x60b8: expected_bits = 16; break; // Zero torque/probe.
                default: break;
                }
            } else {
                // Other input fields are read-only and can safely be skipped.
                expected_bits = bits;
                if (index == 0x6041) { expected_bits = 16; offset = &status; }
                if (index == 0x603f) { expected_bits = 16; offset = &error; }
                if (index == 0x6064) { expected_bits = 32; offset = &position; }
                if (index == 0x60f4) { expected_bits = 32; offset = &following_error; }
                if (index == 0x60fd) { expected_bits = 32; offset = &digital_inputs; }
                if (!torque.observe(index, sub, bits, bytes)) {
                    printf("PDO %04X:%02zX: objek torque 6077 harus subindex 0, 16 bit, tanpa duplikasi.\n",
                           mapping, i + 1);
                    return false;
                }
            }
            bool duplicate = false;
            if (is_rx && index) {
                for (size_t j = 0; j < i; ++j)
                    if ((entries[j] >> 8) == (entry >> 8)) duplicate = true;
            }
            if (bits != expected_bits || ((is_rx || offset) && sub != 0) ||
                (offset && *offset >= 0) || duplicate) {
                printf("PDO %04X:%02zX tidak aman untuk uji: %04X:%02X/%u bit "
                       "(objek, ukuran, subindex, atau duplikasi).\n", mapping, i + 1, index, sub, bits);
                return false;
            }
            if (offset) *offset = bytes;
            bytes += bits / 8;
        }
        if ((is_rx && (control < 0 || target < 0)) ||
            (!is_rx && (status < 0 || error < 0 || position < 0))) {
            printf("PDO %04X tidak memuat objek wajib untuk uji posisi tanpa enable.\n", mapping);
            return false;
        }
        printf("PDO %04X tervalidasi: %d byte.\n", mapping, bytes);
        return true;
    }

    bool unchanged(ecx_contextt *ctx, uint16_t slave = 1) const {
        Layout current(assignment);
        current.from_esi = from_esi;
        if (!current.load(ctx, slave, false) || current.mapping != mapping || current.entries != entries) {
            printf("Slave %d: Assignment/mapping berubah selama setup; uji dibatalkan.\n", slave);
            return false;
        }
        return true;
    }
};

int64_t ns(const timespec &t) { return int64_t(t.tv_sec) * 1000000000 + t.tv_nsec; }
timespec as_time(int64_t t) { return {time_t(t / 1000000000), long(t % 1000000000)}; }
int64_t now_ns() { timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t); return ns(t); }

// Absolute monotonic deadlines avoid accumulating the processing time as drift.
// Phase correction follows the DC reference; late cycles are counted, not hidden.
class CycleClock {
    int64_t next;
public:
    int late_cycles = 0;
    int64_t max_late_ns = 0;
    CycleClock() {
        timespec t{};
        clock_gettime(CLOCK_MONOTONIC, &t);
        next = ns(t);
    }
    bool wait(int64_t dc, const volatile sig_atomic_t *running) {
        int64_t phase = (dc - 50000) % period_ns;
        if (phase < -period_ns / 2) phase += period_ns;
        if (phase > period_ns / 2) phase -= period_ns;
        next += period_ns - (dc ? phase / 100 : 0);
        const timespec deadline = as_time(next);
        int rc;
        do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr); }
        while (rc == EINTR && *running);
        if (!*running || rc != 0) return false;
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        const int64_t late = ns(now) - next;
        max_late_ns = std::max(max_late_ns, late);
        if (late >= period_ns) {
            ++late_cycles;
            next = ns(now); // Do not send a burst to catch up missed deadlines.
        }
        return true;
    }
};

uint16_t get16(const uint8_t *p) { uint16_t x; memcpy(&x, p, 2); return etohs(x); }
int32_t get32(const uint8_t *p) { uint32_t x; memcpy(&x, p, 4); return int32_t(etohl(x)); }

bool exchange(ecx_contextt *ctx, int expected, bool check_wkc,
              const Layout &rx, const Layout &tx)
{
    for (int i = 1; i <= ctx->slavecount; ++i) {
        auto &s = ctx->slavelist[i];
        // All other outputs retain their verified zero/preserved initialization.
        memset(s.outputs + rx.control, 0, 2);
    }
    ecx_send_processdata(ctx);
    const int wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
    if (check_wkc && wkc != expected) {
        printf("GAGAL: WKC=%d expected=%d; data tidak digunakan.\n", wkc, expected);
        return false;
    }
    if (wkc == expected) {
        for (int i = 1; i <= ctx->slavecount; ++i) {
            auto &s = ctx->slavelist[i];
            const uint16_t sw = get16(s.inputs + tx.status);
            if (sw & 0x0004) {
                printf("GAGAL: Slave %d status servo masih enabled (SW=%04X).\n", i, sw);
                return false;
            }
            // Hold the reported position even though operation stays disabled.
            memcpy(s.outputs + rx.target, s.inputs + tx.position, 4);
        }
    }
    return true;
}
} // namespace

static int run_bus(const char *ifname, const volatile sig_atomic_t *running, bool use_esi, MotionTrial *motion, bool monitor_mode = false, bool control_mode = false, int initial_rpm = 25)
{
    /* Naikkan prioritas scheduling ke SCHED_FIFO agar jitter timer lebih kecil.
     * Memerlukan sudo/root. Gagal tidak fatal — hanya memberikan peringatan. */
    {
        struct sched_param sp{};
        sp.sched_priority = 50;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
            printf("PERINGATAN: Gagal set SCHED_FIFO (errno=%d); timing mungkin tidak presisi.\n", errno);
        else
            printf("SCHED_FIFO priority=50 aktif (mengurangi jitter timer).\n");
    }
    if (motion) printf("Mode: uji putar PP 4×360 derajat +524288 unit, poros bebas; enable hanya setelah validasi.\n");
    else if (control_mode) printf("Mode: Kontrol Interaktif 3-Servo PP Mode (Kecepatan Awal: %d RPM).\n", initial_rpm);
    else if (monitor_mode) printf("Mode: Monitor Real-Time Encoder Internal (Tanpa Gerakan/Enable Motor).\n");
    else printf("Mode: uji PDO/DC 5000 siklus, 1 ms; control word selalu 0x0000.\n");
    auto storage = std::make_unique<ecx_contextt>();
    auto *ctx = storage.get();
    if (!ecx_init(ctx, ifname)) {
        printf("Gagal membuka '%s'; periksa antarmuka dan hak raw socket.\n", ifname);
        return 1;
    }
    // A buffer larger than all possible I/O bits for the single accepted slave.
    uint8_t iomap[16384]{};
    Layout rx{0x1c12}, tx{0x1c13};
    rx.from_esi = tx.from_esi = use_esi;
    if (use_esi) printf("Profil ESI LC10E V1.04: 766/402/204, PDO 1702/1B02, 15/28 byte.\n");
    bool dc_active = false;
    uint16_t brake_release_delay_ms = 0, brake_engage_delay_ms = 0;
    bool ok = [&]() {
        if (ecx_config_init(ctx) <= 0) {
            printf("Tidak ada slave ditemukan.\n");
            return false;
        }
        printf("Slave count=%d\n", ctx->slavecount);
        for (int i = 1; i <= ctx->slavecount; ++i) {
            auto &s = ctx->slavelist[i];
            printf("Slave %d: VendorID=%08X ProductCode=%08X DC=%d\n",
                   i, s.eep_man, s.eep_id, s.hasdc);
            printf("Identitas EEPROM Slave %d: name=%s revision=%08X\n", i, s.name, s.eep_rev);
        }
        if (ctx->slavecount < 1 || ctx->slavecount > 6) {
            printf("Uji mendukung 1 hingga 6 drive yang telah teridentifikasi (766/402).\n");
            return false;
        }
        for (int i = 1; i <= ctx->slavecount; ++i) {
            auto &s = ctx->slavelist[i];
            if (s.eep_man != 0x766 || s.eep_id != 0x402) {
                printf("Slave %d bukan Lichuan LC10E yang telah teridentifikasi (766/402).\n", i);
                return false;
            }
            if (!s.hasdc) {
                printf("Slave %d tidak menyediakan DC.\n", i);
                return false;
            }
        }
        if (use_esi && !lc10e_esi::matches(ctx)) {
            printf("Identitas/revision berbeda dari XML; uji ESI dibatalkan.\n");
            return false;
        }
        // Scan previously reported INIT: wait explicitly for PRE-OP before SDO.
        if (!state(ctx, EC_STATE_PRE_OP)) return false;

        std::vector<int32_t> initial_positions(ctx->slavecount + 1, 0);
        for (int i = 1; i <= ctx->slavecount; ++i) {
            uint16_t sw = 0, error = 0;
            uint32_t position = 0;
            int8_t mode = 0;
            if (!read_sdo(ctx, i, 0x6041, 0, sw) || !read_sdo(ctx, i, 0x603f, 0, error) ||
                !read_sdo(ctx, i, 0x6064, 0, position) || !read_sdo(ctx, i, 0x6061, 0, mode)) return false;
            initial_positions[i] = int32_t(etohl(position));
            printf("Slave %d Awal: SW=%04X ERR=%04X posisi=%d mode=%d\n",
                   i, etohs(sw), etohs(error), initial_positions[i], mode);
            /* Jika drive fault (dari sesi sebelumnya yang crash), coba fault reset
             * sebelum batal. Hanya untuk mode motion/control (rem sudah dilepas, aman).
             * ERR=0x0E08 = Position Following Error: recoverable, coba reset multi-kali. */
            const uint16_t sw_val = etohs(sw);
            const uint16_t err_val = etohs(error);
            const bool battery_warning_only =
                !(sw_val & 0x0008) && (sw_val & 0x0080) && err_val == lc_e_encoder_battery_error;
            if (battery_warning_only) {
                printf("Slave %d WARNING Er.730 (SW=%04X ERR=%04X): tegangan baterai encoder rendah (<3.0V), drive tidak fault; lanjut ke OP (ganti baterai saat power menyala).\n",
                       i, sw_val, err_val);
            }
            const bool has_fault = (sw_val & 8) || (err_val && !battery_warning_only);
            if ((sw_val & 0x0004) || ((motion || control_mode) && has_fault)) {
                if ((motion || control_mode) && has_fault && !(sw_val & 0x0004)) {
                    printf("Slave %d fault terdeteksi (SW=%04X ERR=%04X); mencoba fault reset (maks 3x)...\n",
                           i, etohs(sw), etohs(error));
                    bool cleared = false;
                    bool used_battery_reset = false;
                    const auto write_reset16 = [&](uint16_t index, uint8_t sub, uint16_t value) {
                        uint16_t wire = htoes(value);
                        return ecx_SDOwrite(ctx, i, index, sub, FALSE, sizeof(wire), &wire, EC_TIMEOUTRXM) > 0;
                    };
                    const auto pause_reset_ms = [](int ms) {
                        if (ms > 0) osal_usleep(uint32_t(ms) * 1000u);
                    };
                    for (int attempt = 1; attempt <= 3 && !cleared; ++attempt) {
                        /* Lichuan P0D.20=2 (bila 0x7305) lalu P0D.01=1 + CiA402 Fault Reset bit 7 */
                        if (etohs(error) == lc_e_encoder_battery_error) {
                            used_battery_reset = true;
                            printf("Slave %d ERR=7305 (Er.731/encoder battery) terdeteksi; menjalankan P0D.20=2 -> P0D.01=1...\n", i);
                            reset_encoder_battery_fault(write_reset16, pause_reset_ms);
                        } else {
                            reset_drive_alarm(write_reset16, pause_reset_ms);
                        }
                        uint16_t cw_reset = htoes(0x0080); int sz = 2;
                        ecx_SDOwrite(ctx, i, 0x6040, 0, FALSE, sz, &cw_reset, EC_TIMEOUTRXM);
                        osal_usleep(150000);  /* 150ms: drive proses reset */
                        uint16_t cw_zero = 0; sz = 2;
                        ecx_SDOwrite(ctx, i, 0x6040, 0, FALSE, sz, &cw_zero, EC_TIMEOUTRXM);
                        osal_usleep(150000);
                        /* Baca ulang status setelah reset */
                        if (!read_sdo(ctx, i, 0x6041, 0, sw) || !read_sdo(ctx, i, 0x603f, 0, error)) return false;
                        printf("Slave %d setelah reset #%d: SW=%04X ERR=%04X\n",
                               i, attempt, etohs(sw), etohs(error));
                        const uint16_t sw_after = etohs(sw);
                        const uint16_t err_after = etohs(error);
                        const bool after_warning_only =
                            !(sw_after & 0x0008) && (sw_after & 0x0080) && err_after == lc_e_encoder_battery_error;
                        if ((!(sw_after & 8) && !err_after) || after_warning_only) {
                            cleared = true;
                            printf("Slave %d fault berhasil direset via SDO (percobaan %d).\n", i, attempt);
                        } else if (err_after == 0x0E08 || err_after == 0x8611) {
                            /* ERR=0x0E08: Position Following Error (recoverable).
                             * ERR=0x8611: Position Controller Error (recoverable).
                             * Drive akan membersihkan ini saat PDO loop aktif di OP. */
                            printf("Slave %d ERR=%04X = Position Following Error (recoverable).\n",
                                   i, etohs(error));
                            printf("Slave %d: melanjutkan ke OP -- PDO fault reset akan membersihkan ini.\n", i);
                            cleared = true;  /* anggap ok, PDO reset akan selesaikan */
                        }
                    }
                    if (!cleared && control_mode && !etohs(error) && (etohs(sw) & 8)) {
                        cleared = true;
                    }
                    if (!cleared) {
                        printf("Slave %d: fault tidak dapat direset (ERR=%04X SW=%04X).\n",
                               i, etohs(error), etohs(sw));
                        printf("  >> Solusi: Matikan dan nyalakan ulang drive secara fisik (power cycle).\n");
                        printf("  >> Periksa: kabel encoder, kabel daya motor, beban mekanis.\n");
                        return false;
                    }
                    if (used_battery_reset) {
                        if (!read_sdo(ctx, i, 0x6064, 0, position)) return false;
                        initial_positions[i] = int32_t(etohl(position));
                        printf("ER731_RESET_DONE: slave=%d\n", i);
                        printf("Slave %d posisi setelah reset Er.731: %d\n", i, initial_positions[i]);
                    }
                    if (etohs(sw) & 8) {
                        /* ERR=0000 tapi fault bit masih set: akan di-reset via PDO saat OP aktif. */
                        printf("Slave %d SW=%04X: fault bit sisa (ERR=0000); "
                               "akan direset via PDO saat OP.\n", i, etohs(sw));
                    }
                } else {
                    printf("Slave %d servo sudah enabled atau fault permanen; uji dibatalkan.\n", i);
                    return false;
                }
            }
        }

        // Dump both active maps completely before deciding if their fields are safe.
        const bool rx_read = rx.load(ctx, 1), tx_read = tx.load(ctx, 1);
        if (!rx_read || !tx_read || !rx.validate() || !tx.validate() || !*running) return false;
        if (ctx->slavecount > 1) {
            for (int i = 2; i <= ctx->slavecount; ++i) {
                if (!rx.unchanged(ctx, i) || !tx.unchanged(ctx, i)) return false;
            }
        }
        if (motion) printf("Assignment aktif dipertahankan; parameter profil PP sementara akan diverifikasi.\n");
        else if (control_mode) printf("Assignment aktif dipertahankan; menyiapkan PP mode untuk kontrol interaktif.\n");
        else printf("Menggunakan assignment aktif tanpa menulis SDO/mengganti PDO.\n");
        int8_t commanded_mode = 0;
        uint32_t maximum_speed = 0;
        if (rx.mode >= 0 && !read_sdo(ctx, 1, 0x6060, 0, commanded_mode)) return false;
        if (rx.max_speed >= 0 && !read_sdo(ctx, 1, 0x607f, 0, maximum_speed)) return false;

        if (motion) {
            if (!motion->prepare(ctx)) return false;
            commanded_mode = 1;
            maximum_speed = htoel(MotionTrial::speed);
        }
        if (control_mode) {
            printf("Mode Kontrol Interaktif: Menyiapkan PP mode dan rentang kecepatan 0-3000 RPM untuk %d slave...\n",
                   ctx->slavecount);
            uint32_t speed = (initial_rpm > 0) ? (uint32_t)((uint64_t)initial_rpm * 131072 / 60) : 0;
            if (initial_rpm > 0 && speed < 2184) speed = 2184;
            auto write_sdo_checked = [&](int slave, uint16_t index, uint8_t sub, int size, uint32_t value) -> bool {
                const auto result = verified_sdo_write(size, value,
                    [&](int write_size, uint8_t *bytes) {
                        return ecx_SDOwrite(ctx, slave, index, sub, FALSE,
                                            write_size, bytes, EC_TIMEOUTRXM);
                    },
                    [&](int &actual_size, uint8_t *bytes) {
                        return ecx_SDOread(ctx, slave, index, sub, FALSE,
                                           &actual_size, bytes, EC_TIMEOUTRXM);
                    });
                printf("Slave %d SDO 0x%04X:%02X = %u -> write_WKC=%d read_WKC=%d "
                       "size=%d/%d readback=%u [%s] reason=%s\n",
                       slave, index, sub, value, result.write_wkc, result.read_wkc,
                       result.actual_size, size, result.readback, result.ok() ? "OK" : "ERROR",
                       sdo_write_failure_name(result.failure));
                if (!result.ok()) errors(ctx);
                return result.ok();
            };

            for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                const auto read_brake = [&](uint16_t index, uint8_t sub, uint16_t &value) {
                    uint16_t wire = 0;
                    if (!read_sdo(ctx, slv, index, sub, wire)) return false;
                    value = etohs(wire);
                    return true;
                };
                const auto write_brake = [&](uint16_t index, uint8_t sub, uint16_t value) {
                    uint16_t wire = htoes(value);
                    return ecx_SDOwrite(ctx, slv, index, sub, FALSE, sizeof(wire), &wire, EC_TIMEOUTRXM) > 0;
                };
                const auto read_u32 = [&](uint16_t index, uint8_t sub, uint32_t &value) {
                    uint32_t wire = 0;
                    if (!read_sdo(ctx, slv, index, sub, wire)) return false;
                    value = etohl(wire);
                    return true;
                };
                const auto write_u32 = [&](uint16_t index, uint8_t sub, uint32_t value) {
                    uint32_t wire = htoel(value);
                    return ecx_SDOwrite(ctx, slv, index, sub, FALSE, sizeof(wire), &wire, EC_TIMEOUTRXM) > 0;
                };
                const auto pause_brake_ms = [](int ms) {
                    if (ms > 0) osal_usleep(uint32_t(ms) * 1000u);
                };
                if (slv == weld_slave_id) {
                    (void)clear_stale_ethercat_weld_mode(read_brake, write_brake, write_u32, pause_brake_ms);
                    const WeldApplyResult wres = set_do1_weld_output_ethercat(
                        false, read_brake, write_brake, read_u32, write_u32, pause_brake_ms);
                    if (!wres.ok) {
                        printf("WELD_ERROR: slave=%d failed to initialize DO1 weld output OFF (reason=%s).\n",
                               weld_slave_id, wres.reason.empty() ? "unknown" : wres.reason.c_str());
                        return false;
                    }
                    if (wres.do_mon_before >= 0 && wres.do_mon_after >= 0)
                        printf("WELD_OUTPUT: state=0 slave=%d mode=60FE force=0 mask=0x00000000 out=0x00000000 do_mon=0x%02X->0x%02X\n",
                               weld_slave_id, wres.do_mon_before, wres.do_mon_after);
                    else
                        printf("WELD_OUTPUT: state=0 slave=%d mode=60FE force=0 mask=0x00000000 out=0x00000000\n",
                               weld_slave_id);
                }
                if (!configure_do2_brake(read_brake, write_brake, pause_brake_ms)) {
                    printf("BRAKE_AUTO_ERROR: slave=%d; DO2 BK configuration/readback failed, or forced/external DO source active. Enable cancelled.\n", slv);
                    return false;
                }
                printf("BRAKE_AUTO_CONFIG: slave=%d do2_function=9 do2_logic=%u source=0 force=0\n", slv, brake_do2_logic);
                uint16_t release = 0, engage = 0, rotating = 0;
                if (!read_brake(0x2002, 0x0A, release) || release > 500
                    || !read_brake(0x2002, 0x0B, engage) || engage > 1000
                    || !read_brake(0x2002, 0x0D, rotating) || rotating > 1000) {
                    printf("BRAKE_AUTO_ERROR: slave=%d brake timing readback failed.\n", slv);
                    return false;
                }
                brake_release_delay_ms = std::max(brake_release_delay_ms, release);
                brake_engage_delay_ms = std::max(brake_engage_delay_ms, std::max(engage, rotating));
                if (!configure_profile_sdos([&](const ProfileSdoSetting &setting) {
                        return write_sdo_checked(slv, setting.index, setting.sub, setting.size, setting.value);
                    })) {
                    printf("PROFILE_CONFIG_ERROR: slave=%d; PP profile write/readback failed. Enable cancelled.\n", slv);
                    return false;
                }
            }
            commanded_mode = 1;
            maximum_speed = htoel(speed);
        }
        if (!*running) return false;
        ctx->manualstatechange = 1;
        if (use_esi && !lc10e_esi::begin_mapping(ctx)) return false;
        const int mapped_bytes = ecx_config_map_group(ctx, iomap, 0);
        const bool supplied = use_esi ? lc10e_esi::end_mapping() : false;
        if (use_esi && !supplied) {
            printf("SOEM tidak menggunakan profil ESI; dibatalkan.\n");
            return false;
        }
        for (int i = 1; i <= ctx->slavecount; ++i) {
            printf("Slave %d SOEM config_map: Output=%u Input=%u byte\n",
                   i, ctx->slavelist[i].Obytes, ctx->slavelist[i].Ibytes);
        }
        if (!validate_pdo_iomap(ctx, iomap, sizeof(iomap), rx.bytes, tx.bytes, mapped_bytes))
            return false;
        if (use_esi) {
            for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                auto &s = ctx->slavelist[slv];
                for (int i = 2; i <= 3; ++i) {
                    ec_smt actual{};
                    const auto &expected_sm = s.SM[i];
                    if (ecx_FPRD(&ctx->port, s.configadr, ECT_REG_SM0 + i * sizeof(ec_smt),
                                 sizeof(actual), &actual, EC_TIMEOUTRET) <= 0 ||
                        actual.StartAddr != expected_sm.StartAddr || actual.SMlength != expected_sm.SMlength ||
                        (etohl(actual.SMflags) & 0x000100ffu) != (etohl(expected_sm.SMflags) & 0x000100ffu)) {
                        printf("Slave %d: Readback SM%d tidak sesuai XML; dibatalkan.\n", slv, i);
                        return false;
                    }
                    printf("Slave %d SM%d readback: alamat=%04X ukuran=%u control=%02X OK\n", slv, i,
                           etohs(actual.StartAddr), etohs(actual.SMlength), etohl(actual.SMflags) & 0xff);
                }
            }
        }

        for (int i = 1; i <= ctx->slavecount; ++i) {
            if (!rx.unchanged(ctx, i) || !tx.unchanged(ctx, i)) return false;
            auto &s = ctx->slavelist[i];
            memset(s.outputs, 0, s.Obytes);
            int32_t pos = initial_positions[i];
            memcpy(s.outputs + rx.target, &pos, 4);
            if (rx.mode >= 0) memcpy(s.outputs + rx.mode, &commanded_mode, 1);
            if (rx.max_speed >= 0) memcpy(s.outputs + rx.max_speed, &maximum_speed, 4);
        }
        if (!ecx_configdc(ctx)) { printf("Konfigurasi DC gagal.\n"); return false; }
        for (int i = 1; i <= ctx->slavecount; ++i) {
            ecx_dcsync0(ctx, i, TRUE, period_ns, 0);
        }
        dc_active = true;
        if (!state(ctx, EC_STATE_SAFE_OP)) return false;

        /* Verifikasi DC register setelah slave masuk SAFE-OP — register baru
         * aktif dan dapat dibaca setelah transisi ke SAFE-OP selesai.        */
        for (int i = 1; i <= ctx->slavecount; ++i) {
            auto &s = ctx->slavelist[i];
            uint8_t activation = 0;
            uint32_t cycle_time = 0;
            if (ecx_FPRD(&ctx->port, s.configadr, ECT_REG_DCSYNCACT, 1, &activation, EC_TIMEOUTRET) <= 0 ||
                ecx_FPRD(&ctx->port, s.configadr, ECT_REG_DCCYCLE0, 4, &cycle_time, EC_TIMEOUTRET) <= 0) {
                printf("Slave %d: Readback DC register gagal (FPRD error).\n", i);
                return false;
            }
            printf("Slave %d DC readback: activation=0x%02X cycle=%u ns (expect %lld ns).\n",
                   i, activation, etohl(cycle_time), (long long)period_ns);
            if ((activation & 3) != 3 || etohl(cycle_time) != (uint32_t)period_ns) {
                printf("Slave %d DC/SYNC0 tidak cocok: activation=0x%02X (expect 0x03), "
                       "cycle=%u (expect %lld).\n",
                       i, activation, etohl(cycle_time), (long long)period_ns);
                return false;
            }
            printf("Slave %d DC SYNC0 aktif: %u ns (readback OK).\n", i, etohl(cycle_time));
        }

        const int expected = ctx->grouplist[0].outputsWKC * 2 + ctx->grouplist[0].inputsWKC;
        if (expected <= 0) return false;
        printf("SAFE-OP tercapai; expected WKC=%d.\n", expected);
        CycleClock clock;
        // SYNC0 starts after SOEM's 100 ms delay; exchange while it settles.
        for (int i = 0; i < 200; ++i)
            if (!clock.wait(ctx->DCtime, running) || !exchange(ctx, expected, false, rx, tx)) return false;
        request_state(ctx, EC_STATE_OPERATIONAL);
        bool operational = false;
        for (int i = 0; i < 2000 && *running; ++i) {
            if (!clock.wait(ctx->DCtime, running) || !exchange(ctx, expected, false, rx, tx)) return false;
            bool all_reached = true;
            for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                if (!reached(ctx, slv, EC_STATE_OPERATIONAL, 0)) {
                    all_reached = false;
                    break;
                }
            }
            if (all_reached) {
                operational = true;
                break;
            }
        }
        if (!operational) { printf("Gagal masuk OP.\n"); states(ctx); return false; }
        printf("EtherCAT OP tercapai; control word tetap 0x0000.\n");
        if (motion) {
            /* Warm-up: tunggu DC SYNC0 stabil. Kernel non-RT memerlukan beberapa
             * detik sebelum slave benar-benar sinkron. Kirim frame terus menerus
             * (CW=0, target=posisi saat ini) dan hitung frame WKC baik.
             * Cycle 4ms × 500 = 2 detik; cukup toleran tanpa terlalu lama. */
            printf("Warm-up DC SYNC0 (4ms cycle, 500 siklus = 2 detik)...\n");
            int good_frames = 0, last_wkc = 0;
            for (int i = 0; i < 500 && *running; ++i) {
                if (!clock.wait(ctx->DCtime, running)) return false;
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    auto &s = ctx->slavelist[slv];
                    memset(s.outputs + rx.control, 0, 2);
                    memcpy(s.outputs + rx.target, s.inputs + tx.position, 4);
                }
                ecx_send_processdata(ctx);
                last_wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
                if (last_wkc == expected) ++good_frames;
            }
            printf("Warm-up selesai: %d/500 frame WKC baik (WKC terakhir=%d expected=%d).\n",
                   good_frames, last_wkc, expected);
            /* Tolak hanya jika benar-benar tidak ada frame yang berhasil. */
            if (good_frames < 10) {
                printf("GAGAL: Hanya %d frame WKC baik dari 500; link EtherCAT bermasalah.\n", good_frames);
                return false;
            }
            return motion->run_cycle(ctx, running);
        }
        if (control_mode) {
            auto drop_rt_priority = []() {
                struct sched_param sp{};
                sp.sched_priority = 0;
                pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
            };
            // Verify 0x6061 == 1 on a non-RT thread while pumping 4ms PDO frames so DC SYNC0 never starves.
            std::atomic<bool> mode_check_done{false};
            std::atomic<int> failed_slave{0};
            std::thread mode_thread([&]() {
                drop_rt_priority();
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    uint8_t mode_disp = 0;
                    int sz = 1;
                    if (ecx_SDOread(ctx, slv, 0x6061, 0, FALSE, &sz, &mode_disp, EC_TIMEOUTRXM) <= 0
                        || sz != 1 || mode_disp != 1) {
                        failed_slave.store(slv, std::memory_order_release);
                        break;
                    }
                }
                mode_check_done.store(true, std::memory_order_release);
            });
            bool bus_ok = true;
            while (!mode_check_done.load(std::memory_order_acquire)) {
                if (!*running || !clock.wait(ctx->DCtime, running) || !exchange(ctx, expected, false, rx, tx)) {
                    bus_ok = false;
                    break;
                }
            }
            mode_thread.join();
            if (!bus_ok) return false;
            if (const int bad_slv = failed_slave.load(std::memory_order_acquire)) {
                printf("START_ERROR: slave=%d PP mode readback failed; no enable.\n", bad_slv);
                return false;
            }
            auto feedback = [&]() {
                std::vector<DriveFeedback> out;
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    auto *in = ctx->slavelist[slv].inputs;
                    out.push_back({get32(in + tx.position), get16(in + tx.status), get16(in + tx.error)});
                }
                return out;
            };
            auto pump_disabled_cycle = [&](const std::vector<uint16_t> &cws, std::vector<DriveFeedback> &frames_out) -> bool {
                if (!*running || !clock.wait(ctx->DCtime, running)) return false;
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    auto &s = ctx->slavelist[slv];
                    const uint16_t cw = (slv - 1 < int(cws.size())) ? cws[slv - 1] : 0;
                    uint16_t wire_cw = htoes(cw);
                    memcpy(s.outputs + rx.control, &wire_cw, 2);
                    memcpy(s.outputs + rx.target, s.inputs + tx.position, 4);
                    if (rx.mode >= 0) { const int8_t m = 1; memcpy(s.outputs + rx.mode, &m, 1); }
                }
                ecx_send_processdata(ctx);
                const int actual = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
                if (actual == expected) frames_out = feedback();
                return true;
            };
            auto frames = feedback();
            const std::vector<uint16_t> zero_cws(ctx->slavecount, 0);
            for (int c = 0; c < 2; ++c) {
                if (!pump_disabled_cycle(zero_cws, frames)) return false;
            }
            const auto needs_startup_reset = [](const DriveFeedback &f) {
                return !f.enabled() && f.fault() && (f.error == lc_e_encoder_battery_error
                    || ((f.status & 8) && (f.error == 0 || f.error == 0x0E08 || f.error == 0x8611)));
            };
            const auto pause_sdo_ms = [](int ms) {
                if (ms > 0) osal_usleep(uint32_t(ms) * 1000u);
            };
            bool attempted_startup_reset = false;
            std::vector<bool> emitted_er731_done(ctx->slavecount + 1, false);
            for (int attempt = 1; attempt <= 2; ++attempt) {
                std::vector<std::pair<int, uint16_t>> targets;
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    const auto &f = frames[slv - 1];
                    if (needs_startup_reset(f)) targets.push_back({slv, f.error});
                }
                if (targets.empty()) break;
                attempted_startup_reset = true;
                printf("ER731_AUTO_RESET: attempt=%d slaves=%zu\n", attempt, targets.size());
                for (const auto &t : targets) {
                    const auto &f = frames[t.first - 1];
                    printf("Slave %d OP fault awal (SW=%04X ERR=%04X); menjalankan auto-reset...\n",
                           t.first, f.status, f.error);
                }
                std::atomic<bool> reset_done{false};
                std::thread reset_thread([&]() {
                    drop_rt_priority();
                    for (const auto &t : targets) {
                        auto write_s = [&](uint16_t idx, uint8_t sub, uint16_t val) {
                            uint16_t wire = htoes(val);
                            return ecx_SDOwrite(ctx, t.first, idx, sub, FALSE, sizeof(wire), &wire, EC_TIMEOUTRXM) > 0;
                        };
                        if (t.second == lc_e_encoder_battery_error) {
                            reset_encoder_battery_fault(write_s, pause_sdo_ms);
                        } else {
                            reset_drive_alarm(write_s, pause_sdo_ms);
                        }
                    }
                    reset_done.store(true, std::memory_order_release);
                });
                bool reset_bus_ok = true;
                while (!reset_done.load(std::memory_order_acquire)) {
                    if (!pump_disabled_cycle(zero_cws, frames)) { reset_bus_ok = false; break; }
                }
                reset_thread.join();
                if (!reset_bus_ok) return false;
                std::vector<uint16_t> pulse_cws(ctx->slavecount, 0);
                for (const auto &t : targets) pulse_cws[t.first - 1] = 0x0080;
                for (int c = 0; c < 50; ++c) {
                    if (!pump_disabled_cycle(pulse_cws, frames)) return false;
                }
                for (int c = 0; c < 40; ++c) {
                    if (!pump_disabled_cycle(zero_cws, frames)) return false;
                }
                for (const auto &t : targets) {
                    if (t.second == lc_e_encoder_battery_error && !emitted_er731_done[t.first]) {
                        emitted_er731_done[t.first] = true;
                        printf("ER731_RESET_DONE: slave=%d\n", t.first);
                    }
                    const auto &f = frames[t.first - 1];
                    printf("Slave %d setelah OP auto-reset #%d: SW=%04X ERR=%04X pos=%d\n",
                           t.first, attempt, f.status, f.error, f.position);
                }
            }
            if (attempted_startup_reset
                && std::any_of(frames.begin(), frames.end(), [](const DriveFeedback &f) { return f.fault(); })) {
                printf("ER731_AUTO_RESET: fault masih aktif setelah 2 percobaan (periksa kabel/baterai encoder); kontrol gerak tetap diblokir.\n");
            }
            StartController controller(ctx->slavecount, brake_release_delay_ms, brake_engage_delay_ms);
            controller.rpm = std::max(1, std::min(initial_rpm, max_motor_rpm));
            std::mutex sdo_mutex;
            auto sdo_read16 = [&](int slv, uint16_t idx, uint8_t sub, uint16_t &val) {
                std::lock_guard<std::mutex> lock(sdo_mutex);
                int sz = sizeof(val);
                uint16_t raw = 0;
                if (ecx_SDOread(ctx, slv, idx, sub, FALSE, &sz, &raw, EC_TIMEOUTRXM) <= 0 || sz != sizeof(val))
                    return false;
                val = etohs(raw);
                return true;
            };
            auto sdo_write16 = [&](int slv, uint16_t idx, uint8_t sub, uint16_t val) {
                std::lock_guard<std::mutex> lock(sdo_mutex);
                uint16_t raw = htoes(val);
                return ecx_SDOwrite(ctx, slv, idx, sub, FALSE, sizeof(raw), &raw, EC_TIMEOUTRXM) > 0;
            };
            auto sdo_read32 = [&](int slv, uint16_t idx, uint8_t sub, uint32_t &val) {
                std::lock_guard<std::mutex> lock(sdo_mutex);
                int sz = sizeof(val);
                uint32_t raw = 0;
                if (ecx_SDOread(ctx, slv, idx, sub, FALSE, &sz, &raw, EC_TIMEOUTRXM) <= 0 || sz != sizeof(val))
                    return false;
                val = etohl(raw);
                return true;
            };
            auto sdo_write32 = [&](int slv, uint16_t idx, uint8_t sub, uint32_t val) {
                std::lock_guard<std::mutex> lock(sdo_mutex);
                uint32_t raw = htoel(val);
                return ecx_SDOwrite(ctx, slv, idx, sub, FALSE, sizeof(raw), &raw, EC_TIMEOUTRXM) > 0;
            };
            bool wkc_ok = true;
            bool brake_primed = false;
            bool pending_start_prime = false;
            StartRequest pending_start_req{};
            bool pending_path_prime = false;
            PathRequest pending_path_req{};
            bool pending_free_drive_prime = false;
            AsyncWeldWorker weld_worker(
                [&](bool enable) -> WeldApplyResult {
                    if (ctx->slavecount < weld_slave_id) return {};
                    auto read_w16 = [&](uint16_t idx, uint8_t sub, uint16_t &val) { return sdo_read16(weld_slave_id, idx, sub, val); };
                    auto write_w16 = [&](uint16_t idx, uint8_t sub, uint16_t val) { return sdo_write16(weld_slave_id, idx, sub, val); };
                    auto read_w32 = [&](uint16_t idx, uint8_t sub, uint32_t &val) { return sdo_read32(weld_slave_id, idx, sub, val); };
                    auto write_w32 = [&](uint16_t idx, uint8_t sub, uint32_t val) { return sdo_write32(weld_slave_id, idx, sub, val); };
                    return set_do1_weld_output_ethercat(enable, read_w16, write_w16, read_w32, write_w32, pause_sdo_ms);
                },
                drop_rt_priority);
            AsyncBrakePrimeWorker brake_prime_worker(
                [&]() {
                    // Wait for any pending Standby manual weld OFF (0x200D:12 -> 0) before priming J6 DO2 brake.
                    for (int wait_i = 0; wait_i < 100 && weld_worker.busy(); ++wait_i) pause_sdo_ms(5);
                    for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                        auto read_b = [&](uint16_t idx, uint8_t sub, uint16_t &val) { return sdo_read16(slv, idx, sub, val); };
                        auto write_b = [&](uint16_t idx, uint8_t sub, uint16_t val) { return sdo_write16(slv, idx, sub, val); };
                        if (!prime_do2_brake_in_op(read_b, write_b, pause_sdo_ms)) return false;
                    }
                    return true;
                },
                drop_rt_priority);
            AsyncFaultResetWorker fault_reset_worker(
                [&](const FaultResetRequest &req) -> FaultResetEvent {
                    FaultResetEvent ev;
                    bool all_ok = true;
                    for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                        auto write_r = [&](uint16_t idx, uint8_t sub, uint16_t val) { return sdo_write16(slv, idx, sub, val); };
                        const uint16_t err = (slv - 1 < int(req.slave_errors.size())) ? req.slave_errors[slv - 1] : 0;
                        const uint16_t sw_val = (slv - 1 < int(req.slave_statuses.size())) ? req.slave_statuses[slv - 1] : 0;
                        const bool is_battery_warning_only =
                            !(sw_val & 0x0008) && (sw_val & 0x0080) && err == lc_e_encoder_battery_error;
                        if (err == lc_e_encoder_battery_error && !is_battery_warning_only) {
                            ev.battery_reset_slaves.push_back(slv);
                            all_ok = reset_encoder_battery_fault(write_r, pause_sdo_ms) && all_ok;
                        } else if ((err != 0 && !is_battery_warning_only) || (sw_val & 8)) {
                            all_ok = reset_drive_alarm(write_r, pause_sdo_ms) && all_ok;
                        }
                    }
                    ev.ok = all_ok;
                    return ev;
                },
                drop_rt_priority);
            auto drain_weld_events = [&]() {
                for (const auto &ev : weld_worker.poll_events()) {
                    if (ev.ok) {
                        if (ev.do_mon_before >= 0 && ev.do_mon_after >= 0)
                            printf("WELD_OUTPUT: state=%d slave=%d mode=60FE force=%u mask=0x%08X out=0x%08X do_mon=0x%02X->0x%02X\n",
                                   ev.enable ? 1 : 0, weld_slave_id, ev.force_mode, ev.phys_mask, ev.phys_out,
                                   ev.do_mon_before, ev.do_mon_after);
                        else
                            printf("WELD_OUTPUT: state=%d slave=%d mode=60FE force=%u mask=0x%08X out=0x%08X\n",
                                   ev.enable ? 1 : 0, weld_slave_id, ev.force_mode, ev.phys_mask, ev.phys_out);
                    } else {
                        if (ev.do_mon_before >= 0 && ev.do_mon_after >= 0)
                            printf("WELD_ERROR: slave=%d failed to set DO1 weld output to %d (reason=%s do_mon=0x%02X->0x%02X)\n",
                                   weld_slave_id, ev.enable ? 1 : 0,
                                   ev.reason.empty() ? "unknown" : ev.reason.c_str(),
                                   ev.do_mon_before, ev.do_mon_after);
                        else
                            printf("WELD_ERROR: slave=%d failed to set DO1 weld output to %d (reason=%s)\n",
                                   weld_slave_id, ev.enable ? 1 : 0,
                                   ev.reason.empty() ? "unknown" : ev.reason.c_str());
                    }
                }
            };
            auto drain_fault_reset_events = [&](int64_t now_ts) {
                for (const auto &ev : fault_reset_worker.poll_events()) {
                    for (int slv : ev.battery_reset_slaves) {
                        printf("ER731_RESET_DONE: slave=%d\n", slv);
                    }
                    printf("FAULT_RESET_SDO: done=1 ok=%d\n", ev.ok ? 1 : 0);
                    if (controller.settled_disabled()) {
                        controller.reset(now_ts, frames);
                    }
                }
            };
            auto cycle = [&](int64_t now) {
                controller.tick(now, frames, wkc_ok);
                const uint32_t base_speed = uint32_t(uint64_t(controller.rpm) * 131072 / 60);
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    auto *out = ctx->slavelist[slv].outputs;
                    const auto &axis_out = controller.outputs[slv - 1];
                    uint16_t cw = htoes(axis_out.control);
                    uint32_t target = htoel(uint32_t(axis_out.target));
                    memcpy(out + rx.control, &cw, 2);
                    memcpy(out + rx.target, &target, 4);
                    if (rx.max_speed >= 0) {
                        const uint32_t axis_speed = (axis_out.mode == 8)
                            ? 8000000u
                            : std::max<uint32_t>(2184u, uint32_t(double(base_speed) * axis_out.speed_ratio));
                        uint32_t sp = htoel(axis_speed);
                        memcpy(out + rx.max_speed, &sp, 4);
                    }
                    if (rx.mode >= 0) { const int8_t m = axis_out.mode; memcpy(out + rx.mode, &m, 1); }
                }
                ecx_send_processdata(ctx);
                const int actual = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
                wkc_ok = actual == expected;
                if (wkc_ok) frames = feedback(); // Never consume invalid process input.
                return actual;
            };
            printf("READY_FOR_CONTROL: slaves=%d rpm=%d expected_wkc=%d cycle_ns=%lld start_protocol=2\n",
                   ctx->slavecount, controller.rpm, expected, (long long)period_ns);
            printf("MOTION_STATE: state=STANDBY busy=0 request=0 reason=none\n");
            fflush(stdout);
            const int stdin_flags = fcntl(STDIN_FILENO, F_GETFL, 0);
            fcntl(STDIN_FILENO, F_SETFL, stdin_flags | O_NONBLOCK);
            std::string buffer, last_state;
            bool quit = false;
            int bad_frames = 0;
            int64_t next_stream = 0;
            const auto print_drive_diagnostics = [&]() {
                const size_t count = std::min(frames.size(), controller.outputs.size());
                for (size_t axis = 0; axis < count; ++axis) {
                    const auto &f = frames[axis];
                    const auto &out = controller.outputs[axis];
                    const auto &slave = ctx->slavelist[axis + 1];
                    const PdoTorqueSample torq = read_pdo_torque(slave.inputs, slave.Ibytes, tx.torque, wkc_ok);
                    const int32_t ferr = (wkc_ok && tx.following_error >= 0 && tx.following_error + 4 <= int(slave.Ibytes))
                        ? get32(slave.inputs + tx.following_error) : 0;
                    const uint32_t di = (wkc_ok && tx.digital_inputs >= 0 && tx.digital_inputs + 4 <= int(slave.Ibytes))
                        ? uint32_t(get32(slave.inputs + tx.digital_inputs)) : 0u;
                    printf("DRIVE_DIAGNOSTIC: slave=%zu sw=%04X err=%04X cw=%04X position=%d target=%d phase=%d feedback_valid=%d torq=%d ferr=%d di=%08X\n",
                           axis + 1, f.status, f.error, out.control, f.position, out.target, int(out.phase), wkc_ok,
                           torq.valid ? torq.value : 0, ferr, di);
                }
            };
            auto drain_brake_prime_events = [&](int64_t now_ts) {
                for (bool ok : brake_prime_worker.poll_events()) {
                    if (ok) {
                        brake_primed = true;
                        printf("BRAKE_PRIMED: do2_logic=0->1\n");
                        if (pending_start_prime) {
                            pending_start_prime = false;
                            if (!controller.start(pending_start_req, now_ts, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", pending_start_req.id,
                                       controller.reason.empty() ? "invalid_command" : controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        } else if (pending_path_prime) {
                            pending_path_prime = false;
                            if (!controller.start_path(pending_path_req, now_ts, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", pending_path_req.id,
                                       controller.reason.empty() ? "invalid_command" : controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        } else if (pending_free_drive_prime) {
                            pending_free_drive_prime = false;
                            if (!controller.set_free_drive(true, now_ts, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", controller.request_id,
                                       controller.reason.empty() ? "invalid_free_drive" : controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        }
                    } else {
                        printf("BRAKE_AUTO_ERROR: failed to prime DO2 P04.05 0->1 in OP\n");
                        if (pending_start_prime) {
                            printf("START_REJECTED: request=%u reason=brake_prime_failed\n", pending_start_req.id);
                            print_drive_diagnostics();
                            pending_start_prime = false;
                        }
                        if (pending_path_prime) {
                            printf("START_REJECTED: request=%u reason=brake_prime_failed\n", pending_path_req.id);
                            print_drive_diagnostics();
                            pending_path_prime = false;
                        }
                        if (pending_free_drive_prime) {
                            printf("START_REJECTED: request=%u reason=brake_prime_failed\n", controller.request_id);
                            print_drive_diagnostics();
                            pending_free_drive_prime = false;
                        }
                    }
                }
            };
            while (*running && !quit) {
                if (!clock.wait(ctx->DCtime, running)) break;
                const int64_t now = now_ns();
                char input[4096];
                bool stdin_eof = false;
                while (buffer.size() <= 65536) {
                    const ssize_t n = read(STDIN_FILENO, input, sizeof(input));
                    if (n > 0) {
                        buffer.append(input, size_t(n));
                        continue;
                    }
                    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                        stdin_eof = true;
                    }
                    break;
                }
                if (stdin_eof) break;
                if (buffer.size() > 65536) { printf("START_ERROR: command buffer exceeded limit.\n"); break; }
                size_t newline;
                while ((newline = buffer.find('\n')) != std::string::npos) {
                    const std::string line = buffer.substr(0, newline);
                    buffer.erase(0, newline + 1);
                    std::istringstream command(line);
                    std::string verb;
                    command >> verb;
                    if (verb == "START_TARGETS") {
                        StartRequest request;
                        const bool parsed = parse_start_request(line, ctx->slavecount, request);
                        const bool reset_busy = fault_reset_worker.busy();
                        const bool prime_busy = pending_start_prime || pending_path_prime || pending_free_drive_prime || brake_prime_worker.busy();
                        if (controller.state == StartController::State::Standby && (weld_worker.active() || weld_worker.desired())) {
                            weld_worker.request(false);
                        }
                        if (!parsed || reset_busy || prime_busy) {
                            const char *why = !parsed ? "invalid_command"
                                : (reset_busy ? "fault_reset_busy" : "brake_prime_busy");
                            printf("START_REJECTED: request=%u reason=%s\n", request.id, why);
                            print_drive_diagnostics();
                        } else if (brake_primed || controller.state == StartController::State::Active || controller.state == StartController::State::FreeDrive) {
                            if (!controller.start(request, now, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", request.id, controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        } else if (!controller.validate_start(request, frames, wkc_ok)) {
                            printf("START_REJECTED: request=%u reason=%s\n", request.id, controller.reason.c_str());
                            print_drive_diagnostics();
                        } else {
                            pending_start_prime = true;
                            pending_start_req = request;
                            brake_prime_worker.request();
                        }
                    } else if (verb == "START_PATH") {
                        PathRequest request;
                        const bool parsed = parse_path_request(line, ctx->slavecount, request);
                        const bool reset_busy = fault_reset_worker.busy();
                        const bool prime_busy = pending_start_prime || pending_path_prime || pending_free_drive_prime || brake_prime_worker.busy();
                        if (controller.state == StartController::State::Standby && (weld_worker.active() || weld_worker.desired())) {
                            weld_worker.request(false);
                        }
                        if (!parsed || reset_busy || prime_busy) {
                            const char *why = !parsed ? "invalid_command"
                                : (reset_busy ? "fault_reset_busy" : "brake_prime_busy");
                            printf("START_REJECTED: request=%u reason=%s\n", request.id, why);
                            print_drive_diagnostics();
                        } else if (brake_primed || controller.state == StartController::State::Active || controller.state == StartController::State::FreeDrive) {
                            if (!controller.start_path(request, now, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", request.id, controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        } else if (!controller.validate_path(request, frames, wkc_ok)) {
                            printf("START_REJECTED: request=%u reason=%s\n", request.id, controller.reason.c_str());
                            print_drive_diagnostics();
                        } else {
                            pending_path_prime = true;
                            pending_path_req = std::move(request);
                            brake_prime_worker.request();
                        }
                    } else if (verb == "STOP" || verb == "HALT") {
                        // HALT also cancels an in-flight multi-axis start atomically and turns off welding relay.
                        pending_start_prime = false;
                        pending_path_prime = false;
                        pending_free_drive_prime = false;
                        if (weld_worker.active() || weld_worker.desired()) weld_worker.request(false);
                        controller.stop(now, frames);
                        printf("STOP_ACK: state=%s busy=%d request=%u reason=cancelled\n",
                               controller.state_name(), controller.busy(), controller.request_id);
                    } else if (verb == "FREE_DRIVE") {
                        int enable = 0;
                        if (weld_worker.active() || weld_worker.desired()) weld_worker.request(false);
                        const bool parsed = bool(command >> enable) && (enable == 0 || enable == 1);
                        if (!parsed) {
                            printf("START_REJECTED: request=%u reason=invalid_free_drive\n", controller.request_id);
                            print_drive_diagnostics();
                        } else if (enable == 0) {
                            pending_free_drive_prime = false;
                            if (!controller.set_free_drive(false, now, frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", controller.request_id,
                                       controller.reason.empty() ? "invalid_free_drive" : controller.reason.c_str());
                                print_drive_diagnostics();
                            }
                        } else {
                            const bool reset_busy = fault_reset_worker.busy();
                            const bool prime_busy = pending_start_prime || pending_path_prime || pending_free_drive_prime || brake_prime_worker.busy();
                            if (reset_busy || prime_busy) {
                                printf("START_REJECTED: request=%u reason=%s\n", controller.request_id,
                                       reset_busy ? "fault_reset_busy" : "brake_prime_busy");
                                print_drive_diagnostics();
                            } else if (brake_primed || controller.state == StartController::State::Active || controller.state == StartController::State::FreeDrive) {
                                if (!controller.set_free_drive(true, now, frames, wkc_ok)) {
                                    printf("START_REJECTED: request=%u reason=%s\n", controller.request_id,
                                           controller.reason.empty() ? "invalid_free_drive" : controller.reason.c_str());
                                    print_drive_diagnostics();
                                }
                            } else if (!controller.validate_free_drive(frames, wkc_ok)) {
                                printf("START_REJECTED: request=%u reason=%s\n", controller.request_id, controller.reason.c_str());
                                print_drive_diagnostics();
                            } else {
                                pending_free_drive_prime = true;
                                brake_prime_worker.request();
                            }
                        }
                    } else if (verb == "WELD") {
                        int enable = 0;
                        const bool weld_allowed_state =
                            controller.state == StartController::State::Active
                            || controller.state == StartController::State::Standby;
                        const bool transition_busy = pending_start_prime || pending_path_prime || pending_free_drive_prime
                                                     || fault_reset_worker.busy() || brake_prime_worker.busy();
                        if (!(command >> enable) || (enable != 0 && enable != 1)) {
                            printf("WELD_ERROR: invalid command\n");
                        } else if (ctx->slavecount < weld_slave_id) {
                            printf("WELD_ERROR: slave %d (J6) not connected; welding relay requires J6\n", weld_slave_id);
                        } else if (enable == 1 && (!weld_allowed_state || transition_busy)) {
                            printf("WELD_ERROR: servo must be settled STANDBY or ACTIVE to enable welding relay\n");
                        } else {
                            weld_worker.request(enable == 1);
                        }
                    } else if (verb == "BLEND_TARGETS") {
                        int blend_rpm = controller.rpm;
                        std::vector<int32_t> blend_pos;
                        if (!parse_blend_request(line, ctx->slavecount, blend_rpm, blend_pos)
                            || !controller.blend_targets(blend_pos, blend_rpm, now, frames, wkc_ok)) {
                            printf("START_ERROR: BLEND_TARGETS rejected (%s).\n",
                                   controller.reason.empty() ? "invalid_command" : controller.reason.c_str());
                        }
                    } else if (verb == "STEP") {
                        int sid = 0, speed = controller.rpm;
                        int64_t delta = 0;
                        if (!(command >> sid >> delta >> speed) || sid < 1 || sid > ctx->slavecount
                            || !controller.step(sid - 1, delta, speed, now, frames, wkc_ok)) {
                            printf("START_ERROR: STEP rejected; start and enable first.\n");
                        }
                    } else if (verb == "SET_RPM") {
                        int speed = 0;
                        if (command >> speed && speed >= 1 && speed <= max_motor_rpm) {
                            controller.rpm = speed;
                        }
                    } else if (verb == "FAULT_RESET") {
                        if (!controller.settled_disabled() || pending_start_prime || pending_path_prime || pending_free_drive_prime) {
                            printf("START_ERROR: fault reset rejected while active.\n");
                        } else if (fault_reset_worker.busy() || brake_prime_worker.busy()) {
                            printf("START_ERROR: fault reset already in progress.\n");
                        } else {
                            FaultResetRequest req;
                            for (const auto &f : frames) {
                                req.slave_errors.push_back(f.error);
                                req.slave_statuses.push_back(f.status);
                            }
                            fault_reset_worker.request(std::move(req));
                            printf("FAULT_RESET_SDO: started=1\n");
                        }
                    } else if (verb == "QUIT") {
                        quit = true;
                        pending_start_prime = false;
                        pending_path_prime = false;
                        pending_free_drive_prime = false;
                        controller.stop(now, frames, true);
                        break;
                    } else if (!verb.empty()) {
                        printf("START_ERROR: unsupported command %s\n", verb.c_str());
                    }
                }
                if (quit) break;
                const int wkc = cycle(now);
                if (!wkc_ok) { if (++bad_frames > 12) break; } else bad_frames = 0;
                if (controller.settled_disabled() && !pending_start_prime && !pending_path_prime && !pending_free_drive_prime && !brake_prime_worker.busy()) {
                    brake_primed = false;
                }
                const bool weld_state_allowed =
                    controller.state == StartController::State::Active
                    || controller.state == StartController::State::Standby
                    || (controller.state == StartController::State::BrakeWait && controller.rearm_from_active);
                if ((weld_worker.active() || weld_worker.desired()) && (!wkc_ok || !weld_state_allowed)) {
                    weld_worker.request(false);
                }
                drain_weld_events();
                drain_fault_reset_events(now);
                drain_brake_prime_events(now);
                std::string state = std::string(controller.state_name()) + ":" + (controller.busy() ? "1" : "0")
                                    + ":" + std::to_string(controller.request_id) + ":" + controller.reason;
                if (state != last_state) {
                    printf("MOTION_STATE: state=%s busy=%d request=%u reason=%s\n", controller.state_name(),
                           controller.busy(), controller.request_id, controller.reason.empty() ? "none" : controller.reason.c_str());
                    print_drive_diagnostics();
                    last_state = state;
                }
                if (now >= next_stream) {
                    next_stream = now + 50000000LL;
                    printf("TELEMETRY: ");
                    PdoTorqueSample torques[6]{};
                    for (int axis = 0; axis < 6; ++axis) {
                        const auto f = axis < int(frames.size()) ? frames[axis] : DriveFeedback{};
                        if (axis < ctx->slavecount) {
                            const auto &slave = ctx->slavelist[axis + 1];
                            torques[axis] = read_pdo_torque(slave.inputs, slave.Ibytes, tx.torque, wkc == expected);
                        }
                        printf("pos%d=%d sw%d=%04X torq%d=%d ", axis + 1, f.position, axis + 1, f.status, axis + 1, torques[axis].value);
                    }
                    printf("wkc=%d expected_wkc=%d motion_state=%s motion_busy=%d request_id=%u",
                           wkc, expected, controller.state_name(), controller.busy(), controller.request_id);
                    for (int axis = 0; axis < 6; ++axis)
                        printf(" torque_valid%d=%d", axis + 1, torques[axis].valid);
                    for (int axis = 0; axis < 6; ++axis) {
                        const auto f = axis < int(frames.size()) ? frames[axis] : DriveFeedback{};
                        printf(" err%d=%04X", axis + 1, f.error);
                    }
                    printf("\n");
                }
                fflush(stdout);
            }
            fcntl(STDIN_FILENO, F_SETFL, stdin_flags);
            pending_start_prime = false;
            pending_path_prime = false;
            pending_free_drive_prime = false;
            if (weld_worker.active() || weld_worker.desired()) weld_worker.request(false);
            controller.stop(now_ns(), frames, true);
            // Keep timing and PDO exchange alive during brake engagement & DO1 shutdown, even after SIGTERM.
            const volatile sig_atomic_t finishing = 1;
            const int64_t cleanup_deadline = now_ns() + 2500000000LL;
            do {
                if (!clock.wait(ctx->DCtime, &finishing)) break;
                const int64_t t_now = now_ns();
                cycle(t_now);
                drain_weld_events();
                drain_fault_reset_events(t_now);
                drain_brake_prime_events(t_now);
            } while ((!controller.settled_disabled() || weld_worker.busy() || fault_reset_worker.busy() || brake_prime_worker.busy())
                     && now_ns() < cleanup_deadline);
            weld_worker.stop();
            fault_reset_worker.stop();
            brake_prime_worker.stop();
            drain_weld_events();
            drain_fault_reset_events(now_ns());
            drain_brake_prime_events(now_ns());
            printf("MOTION_STATE: state=%s busy=%d request=%u reason=disconnected\n",
                   controller.state_name(), controller.busy(), controller.request_id);
            print_drive_diagnostics();
            fflush(stdout);
            return controller.settled_disabled();
        }
        if (monitor_mode) {
            printf("Mode Monitor Aktif: Menyiarkan posisi encoder 1 & 2 secara real-time (20 Hz)...\n");
            int64_t next_stream = now_ns();
            int wkc_fail_count = 0;
            while (*running) {
                if (!clock.wait(ctx->DCtime, running)) return false;
                for (int i = 1; i <= ctx->slavecount; ++i) {
                    auto &s = ctx->slavelist[i];
                    memset(s.outputs + rx.control, 0, 2);
                    memcpy(s.outputs + rx.target, s.inputs + tx.position, 4);
                }
                ecx_send_processdata(ctx);
                const int wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
                if (wkc != expected) {
                    wkc_fail_count++;
                    if (wkc_fail_count > 10) {
                        printf("GAGAL: WKC=%d expected=%d selama %d siklus berturut-turut; monitor berhenti.\n",
                               wkc, expected, wkc_fail_count);
                        return false;
                    }
                } else {
                    wkc_fail_count = 0;
                }
                for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                    auto &s = ctx->slavelist[slv];
                    const uint16_t status_word = get16(s.inputs + tx.status), error_code = get16(s.inputs + tx.error);
                    if ((status_word & 0x0008) || error_code) {
                        printf("Fault drive Slave %d: SW=%04X ERR=%04X\n", slv, status_word, error_code);
                        return false;
                    }
                }
                if (now_ns() >= next_stream) {
                    next_stream = now_ns() + 50000000LL; // 20 Hz (50 ms)
                    printf("TELEMETRY: ");
                    PdoTorqueSample torques[4]{};
                    for (int axis = 0; axis < 4; ++axis) {
                        int32_t position = 0;
                        uint16_t status_word = 0;
                        if (axis < ctx->slavecount) {
                            const auto &slave = ctx->slavelist[axis + 1];
                            position = get32(slave.inputs + tx.position);
                            status_word = get16(slave.inputs + tx.status);
                            torques[axis] = read_pdo_torque(slave.inputs, slave.Ibytes, tx.torque, wkc == expected);
                        }
                        printf("pos%d=%d sw%d=%04X torq%d=%d ", axis + 1, position,
                               axis + 1, status_word, axis + 1, torques[axis].value);
                    }
                    printf("wkc=%d expected_wkc=%d", wkc, expected);
                    for (int axis = 0; axis < 4; ++axis)
                        printf(" torque_valid%d=%d", axis + 1, torques[axis].valid);
                    printf("\n");
                    fflush(stdout);
                }
            }
            return true;
        }
        const int64_t start_dc = ctx->DCtime;
        for (int i = 1; i <= test_cycles; ++i) {
            if (!clock.wait(ctx->DCtime, running) || !exchange(ctx, expected, true, rx, tx)) return false;
            for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                auto &s = ctx->slavelist[slv];
                const uint16_t status_word = get16(s.inputs + tx.status), error_code = get16(s.inputs + tx.error);
                if ((status_word & 0x0008) || error_code) {
                    printf("Fault drive Slave %d: SW=%04X ERR=%04X; tidak melakukan reset otomatis.\n",
                           slv, status_word, error_code);
                    return false;
                }
                if (i == 1 || i % 1000 == 0) {
                    printf("[%d/%d] Slave %d: WKC=%d/%d SW=%04X ERR=%04X posisi=%d DC=%lld ns\n",
                           i, test_cycles, slv, expected, expected, status_word, error_code,
                           get32(s.inputs + tx.position), static_cast<long long>(ctx->DCtime));
                    if (!reached(ctx, slv, EC_STATE_OPERATIONAL, 0)) {
                        printf("Slave %d kehilangan OP.\n", slv); return false;
                    }
                }
            }
        }
        printf("Timing: terlambat >=1 ms=%d, keterlambatan maksimum=%.1f us.\n",
               clock.late_cycles, clock.max_late_ns / 1000.0);
        if (ctx->DCtime <= start_dc) { printf("DC time tidak bertambah.\n"); return false; }
        printf("LULUS komunikasi: 5000 siklus WKC sesuai, OP bertahan, servo tidak enabled.\n");
        return true;
    }();

    bool stop_ok = true;
    if (motion && motion->started()) {
        stop_ok = motion->stop(ctx);
        ok = ok && stop_ok;
    }
    if (!ok) { printf("Uji belum lulus atau dihentikan.\n"); states(ctx); }
    // Leave OP before disabling SYNC0. No assignment/SDO writes need restoration.
    bool cleaned = true;
    if (ctx->slavecount > 0) {
        if (dc_active) {
            const bool preop = state(ctx, EC_STATE_PRE_OP, true);
            cleaned = preop;
            for (int slv = 1; slv <= ctx->slavecount; ++slv)
                ecx_dcsync0(ctx, slv, FALSE, 0, 0);
            if (!cleaned) printf("PERHATIAN: pemulihan state belum terkonfirmasi.\n");
        } else {
            printf("SYNC0 belum diaktifkan.\n");
        }
        if (motion && motion->changed()) {
            if (!dc_active) cleaned = state(ctx, EC_STATE_PRE_OP, true) && cleaned;
            if (cleaned && stop_ok) cleaned = motion->restore(ctx) && cleaned;
            else { printf("Parameter belum dipulihkan: stop/PRE-OP belum terkonfirmasi.\n"); cleaned = false; }
        }
        printf("Assignment PDO tidak diubah oleh uji ini.\n");
        if (!state(ctx, EC_STATE_INIT, true)) cleaned = false;
    }
    ecx_close(ctx);
    if (motion) printf("Selesai uji putar; tanpa fault reset/re-enable. Hasil=%s\n", ok && cleaned ? "LULUS" : "BELUM LULUS");
    else if (monitor_mode) printf("Selesai monitoring; servo tetap aman/disabled. Hasil=%s\n", ok && cleaned ? "LULUS" : "BELUM LULUS");
    else printf("Selesai; tidak mengirim enable atau fault reset. Hasil=%s\n",
                ok && cleaned ? "LULUS" : "BELUM LULUS");
    return ok && cleaned ? 0 : 1;
}

int check_pdo(const char *ifname, const volatile sig_atomic_t *running, bool use_esi)
{
    return run_bus(ifname, running, use_esi, nullptr);
}

int test_rotate(const char *ifname, const volatile sig_atomic_t *running)
{
    MotionTrial motion;
    return run_bus(ifname, running, true, &motion);
}

int monitor_encoders(const char *ifname, const volatile sig_atomic_t *running)
{
    return run_bus(ifname, running, true, nullptr, true);
}

int dance_trial(const char *ifname, const volatile sig_atomic_t *running)
{
    MotionTrial motion;
    motion.set_dance_mode();
    return run_bus(ifname, running, true, &motion);
}

int control_interactive(const char *ifname, const volatile sig_atomic_t *running, int initial_rpm)
{
    return run_bus(ifname, running, true, nullptr, false, true, initial_rpm);
}

int provision_brake_eeprom(const char *ifname, const volatile sig_atomic_t *running)
{
    printf("Mode Provisioning EEPROM Rem DO2: menyimpan P04.04=9 (BK) dan P04.05=1 di PRE-OP (tanpa P02.01).\n");
    auto storage = std::make_unique<ecx_contextt>();
    auto *ctx = storage.get();
    if (!ecx_init(ctx, ifname)) {
        printf("Gagal membuka '%s'; periksa antarmuka dan hak raw socket.\n", ifname);
        return 1;
    }
    bool all_ok = false;
    int saved_slaves = 0;
    if (ecx_config_init(ctx) <= 0) {
        printf("Tidak ada slave ditemukan.\n");
    } else if (ctx->slavecount < 1 || ctx->slavecount > 6) {
        printf("Mendukung 1 hingga 6 drive (766/402); terdeteksi=%d.\n", ctx->slavecount);
    } else {
        bool hw_ok = true;
        for (int i = 1; i <= ctx->slavecount; ++i) {
            if (ctx->slavelist[i].eep_man != 0x766 || ctx->slavelist[i].eep_id != 0x402) {
                printf("Slave %d bukan Lichuan LC10E (766/402).\n", i);
                hw_ok = false;
                break;
            }
        }
        if (hw_ok && state(ctx, EC_STATE_PRE_OP)) {
            all_ok = true;
            for (int slv = 1; slv <= ctx->slavecount; ++slv) {
                if (running && !*running) { all_ok = false; break; }
                const auto read16 = [&](uint16_t idx, uint8_t sub, uint16_t &val) {
                    uint16_t wire = 0;
                    if (!read_sdo(ctx, slv, idx, sub, wire)) return false;
                    val = etohs(wire);
                    return true;
                };
                const auto write16 = [&](uint16_t idx, uint8_t sub, uint16_t val) {
                    uint16_t wire = htoes(val);
                    return ecx_SDOwrite(ctx, slv, idx, sub, FALSE, sizeof(wire), &wire, EC_TIMEOUTRXM) > 0;
                };
                const auto pause_ms = [](int ms) {
                    if (ms > 0) osal_usleep(uint32_t(ms) * 1000u);
                };
                if (save_brake_config_eeprom(read16, write16, pause_ms)) {
                    ++saved_slaves;
                    printf("EEPROM_BRAKE_SAVED: slave=%d do2_function=9 do2_logic=1 p02_01_untouched=1\n", slv);
                } else {
                    all_ok = false;
                    printf("EEPROM_BRAKE_ERROR: slave=%d gagal simpan P04.04=9 P04.05=1 ke EEPROM.\n", slv);
                }
            }
        }
    }
    printf("EEPROM_BRAKE_DONE: ok=%d slaves=%d saved=%d\n", all_ok ? 1 : 0, ctx->slavecount, saved_slaves);
    if (ctx->slavecount > 0) state(ctx, EC_STATE_INIT, true);
    ecx_close(ctx);
    return all_ok ? 0 : 1;
}

