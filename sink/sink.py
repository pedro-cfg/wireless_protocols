#!/usr/bin/env python3
import argparse
import csv
import os
import sys
import numpy as np
import serial

DEFAULT_PORT = '/dev/ttyACM0'
DEFAULT_BAUD = 115200


def interpol_threshold_pdr(points: list[tuple[float, float]], target_pdr: float) -> str:
    if not points:
        return "N/A"
    if points[0][1] < target_pdr:
        return f"< {points[0][0]:.2f}"

    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        if y1 >= target_pdr >= y2:
            val = x1 if y1 == y2 else x1 + ((target_pdr - y1) / (y2 - y1)) * (x2 - x1)
            return f"{val:.2f}"

    return f"> {points[-1][0]:.2f}"


def process_stage_stats(
    tech, pps, num_sensors, latencies, latencies_per_node, reports,
    global_pdr, goodput_kbps, utility_kbps, total_rx, total_dup, total_relayed
):
    print("\n" + "=" * 86)
    print(f"       [{tech}] RESULTS - STAGE: {pps} PACKETS/SECOND (N = {num_sensors} SENSORS)")
    print("=" * 86)

    if latencies:
        lat_arr = np.array(latencies, dtype=np.float64)
        print(f"Total Samples     : {len(lat_arr)}")
        print(f"Mean              : {np.mean(lat_arr):.2f} µs ({np.mean(lat_arr)/1000:.3f} ms)")
        print(f"Std Dev           : {np.std(lat_arr):.2f} µs")
        print(f"Min / Max         : {np.min(lat_arr):.0f} µs / {np.max(lat_arr):.0f} µs")
        print(f"Median (p50)      : {np.median(lat_arr):.2f} µs")
        print(f"90th Percentile   : {np.percentile(lat_arr, 90):.2f} µs")
        print(f"95th Percentile   : {np.percentile(lat_arr, 95):.2f} µs")
        print(f"99th Percentile   : {np.percentile(lat_arr, 99):.2f} µs")

        if len(latencies_per_node) > 1:
            print("\n--- Latency per Reference Node (GPIO) ---")
            print("ID  |  Samples |  Median (µs) |   p95 (µs) |   Max (µs)")
            print("----+----------+--------------+------------+------------")
            for nid in sorted(latencies_per_node.keys()):
                arr = np.array(latencies_per_node[nid], dtype=np.float64)
                print(f"{nid:02d}  | {len(arr):8d} | {np.median(arr):12.2f} | {np.percentile(arr, 95):10.2f} | {np.max(arr):10.0f}")
    else:
        print("No latency samples captured.")

    if reports:
        print("\n--- Delivery Statistics (PDR / RSSI / Relays) ---")
        print("ID  |  Received |     Lost |   PDR (%) |   Avg RSSI ± Std (dBm) |  Dup | Relay | Hops")
        print("----+-----------+----------+-----------+------------------------+------+-------+------")
        for node_id in sorted(reports.keys()):
            r = reports[node_id]
            rssi_str = f"{r['rssi']:6.2f} ± {r['rssi_std']:5.2f}" if r['rx'] > 0 else "      N/A     "
            print(
                f"{node_id:02d}  | {r['rx']:9d} | {r['lost']:8d} | {r['pdr']:8.2f}% | "
                f"{rssi_str:>22} | {r['dup_rx']:4d} | {r['relayed_rx']:5d} | {r['avg_hops']:4.2f}"
            )

    relayed_pct = (total_relayed / total_rx) * 100.0 if total_rx > 0 else 0.0
    print("-" * 86)
    print(f"Active Sensors    : {num_sensors}")
    print(f"Global Network PDR: {global_pdr:.2f}% (RX: {total_rx} | Dup: {total_dup} | Relayed: {total_relayed} [{relayed_pct:.1f}%])")
    print(f"Effective Goodput : {goodput_kbps:.3f} kbps")
    print(f"Utility (G×PDR)   : {utility_kbps:.3f} kbps")
    print("=" * 86 + "\n")


def main():
    parser = argparse.ArgumentParser(description="WSN/IIoT collector and analyzer via Sink USB-JTAG.")
    parser.add_argument("-p", "--port", default=DEFAULT_PORT, help=f"Serial port (default: {DEFAULT_PORT})")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, help=f"Baudrate (default: {DEFAULT_BAUD})")
    parser.add_argument("-n", "--sensors", type=int, default=15, help="Fallback active sensor count if no R, lines are present (default: 15)")
    parser.add_argument("-d", "--duration", type=float, default=180.0, help="Total stage duration in seconds (default: 180)")
    parser.add_argument("-l", "--payload", type=int, default=8, help="Packet payload size in bytes (default: 8)")
    parser.add_argument("-o", "--outdir", default="data", help="Base output directory (default: data)")
    args = parser.parse_args()

    active_window_s = 0.70 * args.duration

    print(f"[*] Connecting to {args.port} (Fallback Sensors={args.sensors}, Active Window={active_window_s:.1f}s, Payload={args.payload}B)...")
    try:
        ser = serial.Serial(args.port, baudrate=args.baud, timeout=1.0)
    except serial.SerialException as e:
        print(f"[!] Failed to open {args.port}: {e}")
        sys.exit(1)

    print("[*] Waiting for data from SINK via USB-JTAG...\n")

    current_tech = "UNKNOWN"
    current_pps = None
    current_csv_path = None
    csv_file = None
    csv_writer = None
    stage_latencies = []
    latencies_per_node = {}
    stage_reports = {}
    global_summary = []
    global_node_reports = []

    def close_current_stage():
        nonlocal csv_file, csv_writer, current_csv_path

        if csv_file and not csv_file.closed:
            csv_file.close()
        csv_file = None
        csv_writer = None

        if current_pps is not None and (stage_latencies or stage_reports):
            stage_active = {nid: r for nid, r in stage_reports.items() if r['rx'] > 0}
            effective_num_sensors = len(stage_active) if stage_active else args.sensors

            if current_csv_path and os.path.exists(current_csv_path):
                final_csv_path = f"{args.outdir}/{current_tech}/dataset_{current_pps}pps_{effective_num_sensors}nos.csv"
                if final_csv_path != current_csv_path:
                    os.replace(current_csv_path, final_csv_path)
                current_csv_path = None

            total_rx = sum(r['rx'] for r in stage_active.values())
            total_dup = sum(r['dup_rx'] for r in stage_active.values())
            total_relayed = sum(r['relayed_rx'] for r in stage_active.values())
            relayed_pct = (total_relayed / total_rx) * 100.0 if total_rx > 0 else 0.0

            if stage_active:
                first_report = next(iter(stage_active.values()))
                expected_per_node = first_report['rx'] + first_report['lost']
                effective_window_s = (expected_per_node / float(current_pps)) if current_pps > 0 else active_window_s
            else:
                expected_per_node = int(round(current_pps * active_window_s))
                effective_window_s = active_window_s

            expected_network = effective_num_sensors * expected_per_node
            global_pdr = (total_rx / expected_network) * 100.0 if expected_network > 0 else 0.0
            goodput_kbps = (total_rx * args.payload * 8.0) / (effective_window_s * 1000.0) if effective_window_s > 0 else 0.0
            utility_kbps = goodput_kbps * (global_pdr / 100.0)

            process_stage_stats(
                current_tech, current_pps, effective_num_sensors, stage_latencies, latencies_per_node,
                stage_active, global_pdr, goodput_kbps, utility_kbps,
                total_rx, total_dup, total_relayed
            )

            if stage_latencies:
                lat_arr = np.array(stage_latencies, dtype=np.float64)
                mean = float(np.mean(lat_arr))
                std = float(np.std(lat_arr))
                median = float(np.median(lat_arr))
                p90 = float(np.percentile(lat_arr, 90))
                p95 = float(np.percentile(lat_arr, 95))
                p99 = float(np.percentile(lat_arr, 99))
                v_max = float(np.max(lat_arr))
            else:
                mean = std = median = p90 = p95 = p99 = v_max = 0.0

            global_summary.append({
                'tech': current_tech,
                'pps': current_pps,
                'sensores': effective_num_sensors,
                'amostras': len(stage_latencies),
                'media': round(mean, 2),
                'std': round(std, 2),
                'mediana': round(median, 2),
                'p90': round(p90, 2),
                'p95': round(p95, 2),
                'p99': round(p99, 2),
                'max': round(v_max, 2),
                'total_rx': total_rx,
                'total_dup': total_dup,
                'total_relayed': total_relayed,
                'relayed_pct': round(relayed_pct, 2),
                'pdr_global': round(global_pdr, 4),
                'goodput_kbps': round(goodput_kbps, 4),
                'utility_kbps': round(utility_kbps, 4),
            })

            for nid in sorted(stage_active.keys()):
                r = stage_active[nid]
                node_lats = latencies_per_node.get(nid, [])
                if node_lats:
                    node_arr = np.array(node_lats, dtype=np.float64)
                    node_lat_median = round(float(np.median(node_arr)), 2)
                    node_lat_p95 = round(float(np.percentile(node_arr, 95)), 2)
                else:
                    node_lat_median = ""
                    node_lat_p95 = ""

                global_node_reports.append({
                    'tech': current_tech,
                    'pps': current_pps,
                    'sensores': effective_num_sensors,
                    'node_id': nid,
                    'rx': r['rx'],
                    'lost': r['lost'],
                    'pdr_pct': round(r['pdr'], 4),
                    'rssi_avg_dbm': round(r['rssi'], 2) if r['rx'] > 0 else "",
                    'rssi_std_dbm': round(r['rssi_std'], 2) if r['rx'] > 0 else "",
                    'dup_rx': r['dup_rx'],
                    'relayed_rx': r['relayed_rx'],
                    'avg_hops': round(r['avg_hops'], 3) if r['rx'] > 0 else "",
                    'lat_samples': len(node_lats),
                    'lat_median_us': node_lat_median,
                    'lat_p95_us': node_lat_p95,
                })

        current_csv_path = None

    try:
        while True:
            raw_line = ser.readline()
            if not raw_line:
                continue

            line = raw_line.decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            if line.startswith('M,'):
                parts = line.split(',')
                event = parts[1]

                if event == 'TECH':
                    close_current_stage()
                    current_tech = parts[2].replace(" ", "_")
                    current_pps = None
                    print(f"\n>>>>>>> STARTING TECHNOLOGY SUITE: {current_tech} <<<<<<<")

                elif event == 'START':
                    close_current_stage()

                    current_pps = int(parts[2])
                    stage_latencies = []
                    latencies_per_node = {}
                    stage_reports = {}

                    os.makedirs(f"{args.outdir}/{current_tech}", exist_ok=True)
                    current_csv_path = f"{args.outdir}/{current_tech}/dataset_{current_pps}pps_tmp.csv"

                    csv_file = open(current_csv_path, 'w', newline='', encoding='utf-8')
                    csv_writer = csv.writer(csv_file)
                    csv_writer.writerow(['node_id', 'seq_num', 'latency_us', 'rssi_dbm', 't_rel_ms', 'hops'])

                    print(f"\n--> [START] ACTIVE Collection: [{current_tech}] {current_pps} pps | Recording...")

                elif event == 'FINISHED':
                    close_current_stage()
                    print("\n[!] GLOBAL FINISH SIGNAL RECEIVED (M,FINISHED).")
                    break

            elif line.startswith('L,'):
                parts = line.split(',')
                if len(parts) >= 5 and csv_writer:
                    try:
                        n_id = int(parts[1])
                        seq = int(parts[2])
                        lat = int(parts[3])
                        rssi = int(parts[4])
                        t_rel_ms = int(parts[5]) if len(parts) >= 6 else ""
                        hops = int(parts[6]) if len(parts) >= 7 else 0

                        stage_latencies.append(lat)
                        latencies_per_node.setdefault(n_id, []).append(lat)
                        csv_writer.writerow([n_id, seq, lat, rssi, t_rel_ms, hops])

                        if len(stage_latencies) % 10 == 0:
                            csv_file.flush()
                            print(f"    [{current_tech}] {current_pps} pps | Samples: {len(stage_latencies)} | Node {n_id:02d} RSSI: {rssi} dBm    ", end='\r')
                    except ValueError:
                        pass

            elif line.startswith('R,'):
                parts = line.split(',')
                if len(parts) >= 6:
                    try:
                        node_id = int(parts[1])
                        rx = int(parts[2])
                        lost = int(parts[3])
                        pdr = float(parts[4])
                        rssi = float(parts[5])
                        rssi_std = float(parts[6]) if len(parts) >= 7 else 0.0
                        dup_rx = int(parts[7]) if len(parts) >= 8 else 0
                        relayed_rx = int(parts[8]) if len(parts) >= 9 else 0
                        avg_hops = float(parts[9]) if len(parts) >= 10 else 0.0

                        stage_reports[node_id] = {
                            'rx': rx,
                            'lost': lost,
                            'pdr': pdr,
                            'rssi': rssi,
                            'rssi_std': rssi_std,
                            'dup_rx': dup_rx,
                            'relayed_rx': relayed_rx,
                            'avg_hops': avg_hops,
                        }
                    except ValueError:
                        pass

    except KeyboardInterrupt:
        print("\n[!] Collection manually aborted.")
        close_current_stage()
    finally:
        if csv_file and not csv_file.closed:
            csv_file.close()
        ser.close()

    if global_summary:
        os.makedirs(args.outdir, exist_ok=True)
        with open(f"{args.outdir}/resumo_estagios.csv", "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(global_summary[0].keys()))
            writer.writeheader()
            writer.writerows(global_summary)

        if global_node_reports:
            with open(f"{args.outdir}/relatorios_nos.csv", "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(global_node_reports[0].keys()))
                writer.writeheader()
                writer.writerows(global_node_reports)

        width = 140
        print("\n" + "#" * width)
        print("                         MULTI-TECHNOLOGY RATE SCALABILITY COMPARATIVE SUMMARY                         ")
        print("#" * width)
        print(
            f"{'Technology':<14} | {'Node':<4} | {'PPS':<5} | {'Samples':<8} | {'Median (µs)':<12} | {'p95 (µs)':<10} | "
            f"{'Max (µs)':<11} | {'Global PDR':<10} | {'Goodput (kbps)':<14} | {'G×PDR (kbps)'}"
        )
        print("-" * width)
        for r in global_summary:
            print(
                f"{r['tech']:<14} | {r['sensores']:<4} | {r['pps']:<5} | {r['amostras']:<8} | {r['mediana']:<12.1f} | {r['p95']:<10.1f} | "
                f"{r['max']:<11.1f} | {r['pdr_global']:>9.2f}% | {r['goodput_kbps']:>14.3f} | {r['utility_kbps']:>12.3f}"
            )
        print("#" * width + "\n")

        seen_techs = []
        for r in global_summary:
            if r['tech'] not in seen_techs:
                seen_techs.append(r['tech'])

        limits_rows = []
        print("=" * width)
        print("              NETWORK OPERATIONAL LIMITS (EFFECTIVE CAPACITY, SATURATION, GOODPUT & G×PDR UTILITY)              ")
        print("=" * width)
        print(
            f"{'Technology':<14} | {'λ_95 (pps/nd)':<13} | {'Λ_95 Total':<11} | {'λ_50 (pps/nd)':<13} | "
            f"{'Λ_50 Total':<11} | {'Max Goodput':<14} | {'Peak G':<6} | {'Max G×PDR':<14} | {'Opt U'}"
        )
        print("-" * width)

        for tech in seen_techs:
            registers = sorted([r for r in global_summary if r['tech'] == tech], key=lambda x: x['pps'])
            n_tech_sensors = max(r['sensores'] for r in registers)
            pdr_curve = [(float(r['pps']), r['pdr_global']) for r in registers]
            total_pdr_curve = [(float(r['pps']) * n_tech_sensors, r['pdr_global']) for r in registers]

            l95_str = interpol_threshold_pdr(pdr_curve, 95.0)
            l50_str = interpol_threshold_pdr(pdr_curve, 50.0)
            l95_tot_str = interpol_threshold_pdr(total_pdr_curve, 95.0)
            l50_tot_str = interpol_threshold_pdr(total_pdr_curve, 50.0)

            best_gp = max(registers, key=lambda x: x['goodput_kbps'])
            max_gp = best_gp['goodput_kbps']
            peak_pps = best_gp['pps']

            best_u = max(registers, key=lambda x: x['utility_kbps'])
            max_u = best_u['utility_kbps']
            opt_u_pps = best_u['pps']

            print(
                f"{tech:<14} | {l95_str:<13} | {l95_tot_str:<11} | {l50_str:<13} | "
                f"{l50_tot_str:<11} | {max_gp:>9.3f} kbps | {peak_pps:<6} | {max_u:>9.3f} kbps | {opt_u_pps}"
            )

            limits_rows.append({
                'tech': tech,
                'sensors': n_tech_sensors,
                'lambda_95_pps_node': l95_str,
                'lambda_95_total_pps': l95_tot_str,
                'lambda_50_pps_node': l50_str,
                'lambda_50_total_pps': l50_tot_str,
                'max_goodput_kbps': round(max_gp, 4),
                'peak_pps_per_node': peak_pps,
                'max_utility_kbps': round(max_u, 4),
                'opt_utility_pps_per_node': opt_u_pps,
            })

        print("=" * width + "\n")

        with open(f"{args.outdir}/limites_rede.csv", "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(limits_rows[0].keys()))
            writer.writeheader()
            writer.writerows(limits_rows)
        print(f"[OK] Tables exported to '{args.outdir}/resumo_estagios.csv', '{args.outdir}/relatorios_nos.csv' and '{args.outdir}/limites_rede.csv'.")


if __name__ == '__main__':
    main()