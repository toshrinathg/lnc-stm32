from asyncio import timeout

import streamlit as st
import serial
import time
import csv
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from datetime import datetime
import numpy as np


# ===================== CONFIG =====================
PORT        = "COM8"
BAUD        = 9600
K           = 6          # min packets needed to recover a generation
GEN_TIMEOUT = 6.0        # seconds of silence before finalizing a generation
OUTPUT_DIR = os.path.join(
    os.path.expanduser("~"),
    "Documents",
    "PROJECT_DOS_PYTHON_DECODE"
)
os.makedirs(OUTPUT_DIR, exist_ok=True)

EXP_LOSS_LEVELS    = [0, 30, 50]
EXP_GENS_PER_LEVEL = 100   # wait for 100 finalized generations per level
PACKET_SIZE  = 8

# ===================== SERIAL =====================
@st.cache_resource
def init_serial():
    try:
        return serial.Serial(PORT, BAUD, timeout=0.05)
    except Exception as e:
        st.error(f"Cannot open {PORT}: {e}")
        return None

ser = init_serial()

# ===================== SESSION STATE INIT =====================
# FIX: Initialize ALL session state keys at the top, once, before anything uses them.
for key, default in [
    ("boot",       False),
    ("crc_fail",   0),
    ("total_pkts", 0),
    ("page",       "home"),
    ("rlnc",       None),
    ("norlnc",     None),
    ("exp",        None),
]:
    if key not in st.session_state:
        st.session_state[key] = default

# Send initial loss command once
if not st.session_state.boot:
    if ser:
        try:
            ser.write(b"LOSS:0\n")
        except:
            pass
    st.session_state.boot = True

# ===================== HELPERS =====================
# ---------------- GF256 ----------------
PRIMITIVE_POLY = 0x11D

gf_exp = [0] * 512
gf_log = [0] * 256

def gf_init():
    x = 1
    for i in range(255):
        gf_exp[i] = x
        gf_log[x] = i
        x <<= 1
        if x & 0x100:
            x ^= PRIMITIVE_POLY
    for i in range(255, 512):
        gf_exp[i] = gf_exp[i - 255]

gf_init()

def gf_add(a, b):
    return a ^ b

def gf_mul(a, b):
    if a == 0 or b == 0:
        return 0
    return gf_exp[gf_log[a] + gf_log[b]]

def gf_inv(a):
    if a == 0:
        raise ZeroDivisionError
    return gf_exp[255 - gf_log[a]]


def validate_decoded(decoded):
    if decoded is None:
        return False

    for row in decoded:
        if row[3] != (row[0] ^ row[1] ^ row[2]):
            return False

    return True

# ---------------- CRC8 ----------------
def crc8(data):
    """CRC-8 using polynomial 0x07 (same as STM32 default)."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc

# ---------------- RLNC DECODER ----------------
def rlnc_decode(packets):
    if len(packets) < K:
        return None

    A = []
    Y = []

    for p in packets:
        if len(p) < 2 + K + PACKET_SIZE:
            continue

        coeffs = list(p[2:2+K])
        data   = list(p[2+K:2+K+PACKET_SIZE])

        A.append(coeffs)
        Y.append(data)

    if len(A) < K:
        return None

    A = np.array(A, dtype=np.uint8)
    Y = np.array(Y, dtype=np.uint8)

    rows = len(A)
    rank = 0

    for col in range(K):
        pivot = -1
        for r in range(rank, rows):
            if A[r][col] != 0:
                pivot = r
                break

        if pivot == -1:
            continue

        A[[rank, pivot]] = A[[pivot, rank]]
        Y[[rank, pivot]] = Y[[pivot, rank]]

        inv = gf_inv(A[rank][col])

        for c in range(K):
            A[rank][c] = gf_mul(A[rank][c], inv)
        for c in range(PACKET_SIZE):
            Y[rank][c] = gf_mul(Y[rank][c], inv)

        for r in range(rows):
            if r != rank and A[r][col] != 0:
                factor = A[r][col]
                for c in range(K):
                    A[r][c] ^= gf_mul(factor, A[rank][c])
                for c in range(PACKET_SIZE):
                    Y[r][c] ^= gf_mul(factor, Y[rank][c])

        rank += 1
        if rank == K:
            break

    if rank < K:
        return None

    return Y[:K]

def send_loss(pct):
    if ser:
        try:
            ser.write(f"LOSS:{pct}\n".encode())
        except:
            pass

def fresh(loss=0):
    return {
        "loss":     loss,
        "total":    0,
        "success":  0,
        "failure":  0,
        "gens":     {},
        "gen_time": {},
        "cur":      {"id": None, "pkts": []},     # live
        "last":     {"id": None, "pkts": []},     # 🔥 stable completed
        "log":      [],
    }

# ===================== SERIAL READER =====================
def read_raw():
    """
    Read packets from serial. 
    FIX: Uses already-initialized session state counters directly.
         No conditional init inside the loop — counters are always present.
    """
    out = []
    if not ser:
        return out
    try:
        while ser.in_waiting:
            if ser.read() != b'\x7E':
                continue
            lb = ser.read(1)
            if not lb:
                continue
            ln = lb[0]
            if ln == 0:
                continue
            pay = ser.read(ln)
            chk = ser.read(1)
            if len(pay) != ln or not chk:
                continue

            # Always increment total packet counter first
            st.session_state.total_pkts += 1

            computed = crc8(pay)
            received = chk[0]

            if computed == received:
                out.append(bytes(pay))
            else:
                # CRC mismatch — increment failure counter
                st.session_state.crc_fail += 1

    except Exception:
        pass
    return out

def ingest(pkts, s, only_systematic=False):
    now = time.time()

    # ================= INGEST =================
    for p in pkts:
        if len(p) < 2:
            continue

        gen = p[0]

        if gen not in s["gens"]:
            s["gens"][gen] = []
            s["gen_time"][gen] = now

        s["gens"][gen].append(bytes(p))

        # LOG
        s["log"].append({"gen": gen, "raw": bytes(p)})
        if len(s["log"]) > 200:
            s["log"] = s["log"][-200:]

        # track latest
        if s["cur"]["id"] is None or gen >= s["cur"]["id"]:
            s["cur"]["id"] = gen
            s["cur"]["pkts"] = s["gens"][gen]

    # ================= FINALIZE =================
    dels = []

    for gid, ps in list(s["gens"].items()):

        if only_systematic:
            ids = set(p[1] for p in ps)
            if all(i in ids for i in range(K)):
                s["success"] += 1
                s["total"] += 1
                s["last"] = {"id": gid, "pkts": list(ps)}
                dels.append(gid)

        else:
            decoded = rlnc_decode(ps)

            if decoded is None:
                continue  # wait for more packets

            elif validate_decoded(decoded):
                s["success"] += 1
            else:
                s["failure"] += 1

            s["total"] += 1
            s["last"] = {"id": gid, "pkts": list(ps)}
            dels.append(gid)

    # ================= TIMEOUT =================
    for gid, ps in list(s["gens"].items()):
        if gid in dels:
            continue

        timeout = GEN_TIMEOUT if only_systematic else (GEN_TIMEOUT * 2)

        if now - s["gen_time"].get(gid, 0) > timeout:

            if only_systematic:
                ids = set(p[1] for p in ps)
                if all(i in ids for i in range(K)):
                    s["success"] += 1
                else:
                    s["failure"] += 1

            else:
                decoded = rlnc_decode(ps)

                if decoded is None:
                    s["failure"] += 1  # timeout → real failure
                elif validate_decoded(decoded):
                    s["success"] += 1
                else:
                    s["failure"] += 1

            s["total"] += 1
            dels.append(gid)

    # ================= CLEANUP =================
    for gid in dels:
        if gid in s["gens"]:
            del s["gens"][gid]
        s["gen_time"].pop(gid, None)

        if s["cur"]["id"] == gid:
            s["cur"] = {"id": None, "pkts": []}
            
# ===================== LAZY STATE INIT =====================
if st.session_state.rlnc is None:
    st.session_state.rlnc = fresh()
if st.session_state.norlnc is None:
    st.session_state.norlnc = fresh()
if st.session_state.exp is None:
    st.session_state.exp = {
        "running": False, "done": False,
        "phase": 0, "results": [], "log": []
    }

# ===================== NAV =====================
def nav(p):
    st.session_state.page = p
    st.rerun()

def home_btn():
    if st.button("🏠 Home"):
        nav("home")

# ===================== CRC METRICS HELPER =====================
def crc_metrics():
    """Return (total_pkts, crc_fail, crc_rate_pct) from session state."""
    total = st.session_state.total_pkts
    fail  = st.session_state.crc_fail
    rate  = (fail / total * 100) if total > 0 else 0.0
    return total, fail, rate

# ===================== HOME =====================
def pg_home():
    st.title("📡 RLNC Monitor")
    st.divider()

    c1, c2 = st.columns(2)
    c3, c4 = st.columns(2)

    with c1:
        st.markdown("### ⚖️ RLNC vs No-RLNC")
        if st.button("Open", key="h2", use_container_width=True):
            nav("compare")

    with c2:
        st.markdown("### 📦 Recovered Packets")
        if st.button("Open", key="h3", use_container_width=True):
            nav("packets")

    with c3:
        st.markdown("### 🧪 Run Experiment")
        if st.button("Run Experiment", key="h4", use_container_width=True):
            st.session_state.exp = {
                "running": False, "done": False,
                "phase": 0, "results": [], "log": []
            }
            nav("experiment")

# ===================== VIEW RLNC LIVE =====================
def pg_rlnc():
    home_btn()
    st.title("📊 View RLNC Live")
    st.divider()

    s = st.session_state.rlnc

    c1, c2 = st.columns(2)
    with c1:
        lv = st.number_input("Set Loss %", 0, 100, value=s["loss"], key="rl_loss")
        if st.button("Apply Loss"):
            send_loss(lv)
            s["loss"] = lv
    with c2:
        if st.button("Reset Stats"):
            st.session_state.rlnc       = fresh(loss=s["loss"])
            st.session_state.crc_fail   = 0
            st.session_state.total_pkts = 0
            s = st.session_state.rlnc

    st.divider()

    pkts = []
    for _ in range(5):
        pkts.extend(read_raw())
        time.sleep(0.01)
    ingest(pkts, s)

    total   = s["total"]
    success = s["success"]
    failure = s["failure"]
    rate    = (success / total * 100) if total > 0 else 0.0

    _, crc_fail, crc_rate = crc_metrics()

    st.subheader("System Stats")
    a, b, c, d, e, f = st.columns(6)
    a.metric("Loss %",       s["loss"])
    b.metric("Generations",  total)
    c.metric("Success",      success)
    d.metric("Failure",      failure)
    e.metric("CRC Failures", crc_fail)
    f.metric("CRC Fail %",   f"{crc_rate:.2f}%")
    st.metric("Success Rate %", f"{rate:.2f}")

    st.divider()
    st.subheader("Current Generation")

    cur = s["last"] if s["last"]["id"] is not None else s["cur"]
    pkts_snapshot = list(cur["pkts"])

    # ===== Compute rank manually =====
    rank = 0
    if len(pkts_snapshot) >= 1:
        A = []
        for p in pkts_snapshot:
            if len(p) >= 2 + K:
                A.append(list(p[2:2+K]))

        if len(A) > 0:
            A = np.array(A, dtype=np.uint8)
            rows = len(A)
            r = 0

            for col in range(K):
                pivot = -1
                for i in range(r, rows):
                    if A[i][col] != 0:
                        pivot = i
                        break
                if pivot == -1:
                    continue

                A[[r, pivot]] = A[[pivot, r]]

                inv = gf_inv(A[r][col])
                for c in range(K):
                    A[r][c] = gf_mul(A[r][c], inv)

                for i in range(rows):
                    if i != r and A[i][col] != 0:
                        factor = A[i][col]
                        for c in range(K):
                            A[i][c] ^= gf_mul(factor, A[r][c])

                r += 1
                if r == K:
                    break

            rank = r

    decoded = rlnc_decode(pkts_snapshot) if pkts_snapshot else None

    # ===== Failure reason =====
    if len(pkts_snapshot) < K:
        status = "❌ Not enough packets"
    elif rank < K:
        status = "❌ Rank deficient"
    elif decoded is None:
        status = "❌ Decode failed"
    elif not validate_decoded(decoded):
        status = "⚠️ Checksum failed"
    else:
        status = "✅ Decodable"

    a, b, c, d = st.columns(4)
    a.metric("Gen ID", cur["id"] if cur["id"] is not None else "—")
    b.metric("Packets Rx", len(pkts_snapshot))
    c.metric("Rank", f"{rank}/{K}")
    d.metric("Status", status)

    time.sleep(0.1)
    st.rerun()

#=======================COMPARE LIVE =====================
def pg_compare():
    home_btn()
    st.title("⚖️ RLNC vs No-RLNC")
    st.divider()

    rl = st.session_state.rlnc
    nr = st.session_state.norlnc

    c1, c2 = st.columns(2)
    with c1:
        st.markdown("**RLNC Loss**")
        lv = st.number_input("Loss %", 0, 100, value=rl["loss"], key="cmp_rl")
        if st.button("Apply", key="cmp_rl_apply"):
            send_loss(lv)
            rl["loss"] = lv
            nr["loss"] = lv
    with c2:
        st.markdown("**No-RLNC Loss**")
        st.info(f"Same as RLNC: **{rl['loss']}%**")

    if st.button("Reset Both", use_container_width=True):
        st.session_state.rlnc   = fresh(loss=rl["loss"])
        st.session_state.norlnc = fresh(loss=rl["loss"])
        rl = st.session_state.rlnc
        nr = st.session_state.norlnc

    st.divider()

    pkts = []
    for _ in range(5):
        pkts.extend(read_raw())
        time.sleep(0.01)

    ingest(pkts, rl, only_systematic=False)
    ingest(pkts, nr, only_systematic=True)

    def show(label, s):
        total   = s["total"]
        success = s["success"]
        failure = s["failure"]
        rate    = (success / total * 100) if total > 0 else 0.0

        cur = s["last"] if s["last"]["id"] is not None else s["cur"]
        pkts_snapshot = list(cur["pkts"])

        decoded = rlnc_decode(pkts_snapshot) if pkts_snapshot else None

        if decoded is None:
            valid = False
        else:
            valid = validate_decoded(decoded)

        st.markdown(f"### {label}")

        a, b, c, d = st.columns(4)
        a.metric("Loss %", s["loss"])
        b.metric("Gen", total)
        c.metric("Success", success)
        d.metric("Failure", failure)

        st.metric("Success Rate %", f"{rate:.2f}")

        st.markdown("**Current Generation**")

        a, b, c = st.columns(3)
        a.metric("Gen ID", cur["id"] if cur["id"] is not None else "—")
        b.metric("Packets Rx", len(pkts_snapshot))
        c.metric("Recoverable", "YES ✅" if valid else "NO ❌")

    show("📡 With RLNC", rl)
    st.divider()
    show("❌ Without RLNC", nr)

    time.sleep(0.05)
    st.rerun()

#===================PACKETS VIEW=====================
def pg_packets():
    home_btn()
    st.title("📦 Encoded → Decoded View")
    st.divider()

    s = st.session_state.rlnc

    # ===== Read packets =====
    pkts = []
    for _ in range(3):
        pkts.extend(read_raw())
        time.sleep(0.01)

    ingest(pkts, s)

    log = s["log"]

    st.metric("Current Loss %", s["loss"])
    st.divider()

    # ===== Group by generation =====
    gen_packets = {}

    for e in log:
        gen = e["gen"]
        raw = e["raw"]

        if gen not in gen_packets:
            gen_packets[gen] = []
        gen_packets[gen].append(raw)

    st.subheader("Recent Generations")

    shown = 0

    for gen in sorted(gen_packets.keys(), reverse=True):
        if shown >= 5:
            break

        packets = gen_packets[gen]

        st.markdown(f"## 🧩 Generation {gen:03d}")

        # ===== Show encoded packets =====
        st.markdown("**📡 Encoded Packets**")
        for p in packets:
            coeffs = list(p[2:2+K])
            st.code(f"ID: {p[1]} | Coeffs: {coeffs}", language="text")

        # ===== Decode =====
        decoded = rlnc_decode(packets)

        # ===== Status =====
        if len(packets) < K:
            st.warning("❌ Not enough packets")

        elif decoded is None:
            st.warning("❌ Not enough independent packets (rank < K)")

        elif not validate_decoded(decoded):
            st.error("⚠️ Decoded but checksum failed")

        else:
            st.success("✅ Decoded correctly")

            # ===== Show decoded IMU =====
            for i, row in enumerate(decoded):
                ax = np.int8(row[0])
                ay = np.int8(row[1])
                az = np.int8(row[2])

                st.markdown(f"• Packet {i}: ax={ax}, ay={ay}, az={az}")

        st.divider()
        shown += 1

    time.sleep(0.3)
    st.rerun()
        
# ===================== EXPERIMENT =====================
def pg_experiment():
    home_btn()
    st.title("🧪 Run Experiment")
    st.caption(
        f"Auto-tests {EXP_LOSS_LEVELS}% packet loss — "
        f"{EXP_GENS_PER_LEVEL} generations each — with & without RLNC. "
        f"Saves CSV + plots to `{OUTPUT_DIR}`"
    )
    st.divider()

    exp = st.session_state.exp

    if not exp["running"] and not exp["done"]:
        if st.button("▶ Start Experiment", use_container_width=True):
            exp["running"]   = True
            exp["done"]      = False
            exp["phase"]     = 0
            exp["results"]   = []
            exp["log"]       = []

            st.session_state.rlnc       = fresh()
            st.session_state.norlnc     = fresh()

            send_loss(EXP_LOSS_LEVELS[0])
            exp["log"].append(f"▶ Phase 1 — {EXP_LOSS_LEVELS[0]}% loss")
            st.rerun()

    if exp["running"]:
        phase_idx    = exp["phase"]
        loss_lvl     = EXP_LOSS_LEVELS[phase_idx]

        rl           = st.session_state.rlnc
        nr           = st.session_state.norlnc

        total_phases = len(EXP_LOSS_LEVELS)
        gens_done    = rl["total"]

        overall = (phase_idx * EXP_GENS_PER_LEVEL + gens_done) / \
                  (total_phases * EXP_GENS_PER_LEVEL)

        st.info(
            f"**Phase {phase_idx+1}/{total_phases} — {loss_lvl}% loss** | "
            f"Generations: **{gens_done}/{EXP_GENS_PER_LEVEL}**"
        )

        st.progress(min(overall, 1.0))

        # -------- READ + INGEST --------
        pkts = read_raw()
        ingest(pkts, rl, only_systematic=False)
        ingest(pkts, nr, only_systematic=True)

        # -------- METRICS --------
        c1, c2 = st.columns(2)

        with c1:
            st.markdown("**RLNC**")
            r = (rl["success"] / rl["total"] * 100) if rl["total"] > 0 else 0
            st.metric("Success Rate", f"{r:.1f}%")
            st.metric("Generations", rl["total"])

        with c2:
            st.markdown("**No-RLNC**")
            r2 = (nr["success"] / nr["total"] * 100) if nr["total"] > 0 else 0
            st.metric("Success Rate", f"{r2:.1f}%")
            st.metric("Generations", nr["total"])

        # -------- PHASE COMPLETE --------
        if rl["total"] >= EXP_GENS_PER_LEVEL:

            rl_rate = (rl["success"] / rl["total"] * 100) if rl["total"] > 0 else 0
            nr_rate = (nr["success"] / nr["total"] * 100) if nr["total"] > 0 else 0

            exp["results"].append({
                "loss":           loss_lvl,
                "rlnc_total":     rl["total"],
                "rlnc_success":   rl["success"],
                "rlnc_failure":   rl["failure"],
                "rlnc_rate":      round(rl_rate, 2),
                "norlnc_total":   nr["total"],
                "norlnc_success": nr["success"],
                "norlnc_failure": nr["failure"],
                "norlnc_rate":    round(nr_rate, 2),
            })

            exp["log"].append(
                f"✅ Phase {phase_idx+1} done — "
                f"RLNC {rl_rate:.1f}% | No-RLNC {nr_rate:.1f}%"
            )

            # -------- NEXT PHASE --------
            next_idx = phase_idx + 1

            if next_idx < total_phases:
                exp["phase"] = next_idx

                st.session_state.rlnc   = fresh()
                st.session_state.norlnc = fresh()

                send_loss(EXP_LOSS_LEVELS[next_idx])

                exp["log"].append(
                    f"▶ Phase {next_idx+1} — {EXP_LOSS_LEVELS[next_idx]}% loss"
                )

            else:
                # -------- DONE --------
                exp["running"] = False
                exp["done"]    = True

                send_loss(0)

                exp["log"].append("🏁 Experiment complete.")
                save_experiment(exp["results"])

        time.sleep(0.05)
        st.rerun()

    # -------- RESULTS --------
    if exp["done"] and exp["results"]:
        show_results(exp["results"])

    # -------- LOG --------
    if exp["log"]:
        st.divider()
        st.subheader("Log")
        for line in reversed(exp["log"]):
            st.text(line)

def save_experiment(results):
    ts   = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_ = os.path.join(OUTPUT_DIR, f"rlnc_{ts}.csv")
    png_ = os.path.join(OUTPUT_DIR, f"rlnc_{ts}.png")
    txt_ = os.path.join(OUTPUT_DIR, f"rlnc_{ts}_summary.txt")

    fields = [
        "loss",
        "rlnc_total", "rlnc_success", "rlnc_failure", "rlnc_rate",
        "norlnc_total", "norlnc_success", "norlnc_failure", "norlnc_rate",
    ]

    with open(csv_, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            w.writerow(r)

    losses = [r["loss"]        for r in results]
    rl_r   = [r["rlnc_rate"]   for r in results]
    nr_r   = [r["norlnc_rate"] for r in results]

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(losses, rl_r, "o-",  lw=2, ms=9, label="RLNC")
    ax.plot(losses, nr_r, "s--", lw=2, ms=9, label="No-RLNC")

    ax.set_xlabel("Packet Loss (%)")
    ax.set_ylabel("Recovery Rate (%)")
    ax.set_title("RLNC vs No-RLNC")
    ax.set_ylim(0, 110)
    ax.set_xticks(losses)
    ax.legend()
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(png_, dpi=150)
    plt.close(fig)

    lines = [
        "=" * 50,
        "Experiment Summary",
        f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        "=" * 50,
        f"{'Loss':<8}{'RLNC%':<10}{'NoRLNC%':<10}",
        "-" * 30,
    ]

    for r in results:
        lines.append(
            f"{r['loss']:<8}{r['rlnc_rate']:<10.2f}{r['norlnc_rate']:<10.2f}"
        )

    lines.append("=" * 50)

    with open(txt_, "w") as f:
        f.write("\n".join(lines))

    st.session_state.exp["csv_"] = csv_
    st.session_state.exp["png_"] = png_
    st.session_state.exp["txt_"] = txt_

def show_results(results):
    st.subheader("📈 Results")

    rows = []
    for r in results:
        rows.append({
            "Loss %":       r["loss"],
            "RLNC %":       f"{r['rlnc_rate']:.2f}",
            "No-RLNC %":    f"{r['norlnc_rate']:.2f}",
            "RLNC Gen":     f"{r['rlnc_success']}/{r['rlnc_total']}",
            "No-RLNC Gen":  f"{r['norlnc_success']}/{r['norlnc_total']}",
        })

    st.table(rows)

    losses = [r["loss"]        for r in results]
    rl_r   = [r["rlnc_rate"]   for r in results]
    nr_r   = [r["norlnc_rate"] for r in results]

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(losses, rl_r, "o-",  lw=2, ms=9, label="RLNC")
    ax.plot(losses, nr_r, "s--", lw=2, ms=9, label="No-RLNC")

    ax.set_xlabel("Packet Loss (%)")
    ax.set_ylabel("Recovery Rate (%)")
    ax.set_title("RLNC vs No-RLNC")
    ax.set_ylim(0, 110)
    ax.set_xticks(losses)
    ax.legend()
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    st.pyplot(fig)
    plt.close(fig)

    exp = st.session_state.exp

    st.divider()

    if "csv_" in exp:
        st.success(f"CSV saved: `{exp['csv_']}`")
    if "png_" in exp:
        st.success(f"Plot saved: `{exp['png_']}`")
    if "txt_" in exp:
        st.success(f"Summary saved: `{exp['txt_']}`")

# ===================== ROUTER =====================
{
    "home":       pg_home,
    "rlnc":       pg_rlnc,
    "compare":    pg_compare,
    "packets":    pg_packets,
    "experiment": pg_experiment,
}.get(st.session_state.page, pg_home)()