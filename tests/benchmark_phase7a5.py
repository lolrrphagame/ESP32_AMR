#!/usr/bin/env python3
"""Reproducible local-only diagnostics microbenchmarks using mock UART/ROS topics."""
import argparse
import json
import math
import os
from pathlib import Path
import resource
import statistics
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tests'))

def pct(values, p):
    if not values: return None
    xs = sorted(values)
    pos = (len(xs) - 1) * p
    lo, hi = math.floor(pos), math.ceil(pos)
    return xs[lo] + (xs[hi] - xs[lo]) * (pos - lo)

def stats(values):
    if not values: return {'sample_count': 0, 'mean_ms': None, 'median_ms': None,
                           'p95_ms': None, 'p99_ms': None, 'max_ms': None, 'stdev_ms': None}
    return {'sample_count': len(values), 'mean_ms': statistics.fmean(values),
            'median_ms': statistics.median(values), 'p95_ms': pct(values, .95),
            'p99_ms': pct(values, .99), 'max_ms': max(values),
            'stdev_ms': statistics.stdev(values) if len(values) > 1 else 0.0}

def rss_kb():
    try:
        for line in Path('/proc/self/status').read_text().splitlines():
            if line.startswith('VmRSS:'): return int(line.split()[1])
    except (OSError, ValueError): pass
    return None

def logger(directory, label, qstats, *, max_bytes=4_000_000):
    from amr_diagnostics import JsonlDiagnostics
    log = JsonlDiagnostics(label, directory=directory, capacity=1024, max_bytes=max_bytes)
    original_emit = log.emit
    def tracked_emit(*args, **kwargs):
        result = original_emit(*args, **kwargs)
        qstats['max_queue_depth'] = max(qstats['max_queue_depth'], log.events.qsize())
        return result
    log.emit = tracked_emit
    original_rotate = log._rotate
    def tracked_rotate():
        start = time.perf_counter_ns(); original_rotate()
        qstats['rotation_ms'].append((time.perf_counter_ns() - start) / 1e6)
    log._rotate = tracked_rotate
    return log

def bench_bridge(mode, repetitions, samples, warmup, directory):
    from amr_diagnostics import JsonlDiagnostics
    from amr_ground_protocol import NS
    from amr_navigation_bridge import NavigationBridge
    from amr_navigation_link import VelocitySample
    from amr_ros2_bridge_v3 import LOOP_PERIOD_S, Uart
    from test_amr_ros2_bridge_v3 import Clock
    from test_amr_uart_startup import Firmware33

    metrics = {'bridge_receive_callback': [], 'bridge_tick_execution': [], 'bridge_invocation_interval': []}
    uart_categories, final_states, shutdown_verified = [], [], []
    log_stats = {'max_queue_depth': 0, 'rotation_ms': [], 'dropped': 0,
                 'flush_ms': [], 'file_bytes': 0, 'writer_rows': 0, 'enqueue_ms': []}
    for rep in range(repetitions):
        clock = Clock()
        # Bridge and fake firmware share the same advancing monotonic clock.
        firmware = Firmware33(clock)
        log = logger(directory, f'phase7a5-bridge-{rep}', log_stats) if mode == 'on' else None
        bridge = NavigationBridge(Uart(firmware, clock.now), monotonic=clock.now,
            wall_ns=clock.wall, sleep=lambda s: setattr(clock, 'seconds', clock.seconds + s),
            report=lambda _: None, diagnostics=log)
        bridge.start(); bridge.update_writer(b'p7a5-mock-owner')
        for _ in range(12):
            clock.seconds += LOOP_PERIOD_S; bridge.tick()
        all_calls = []
        last_start = None
        total = warmup + samples
        for i in range(total):
            clock.seconds += LOOP_PERIOD_S
            wall = clock.wall()
            command = VelocitySample((.05, 0., 0., 0., 0., 0.),
                {'source_timestamp': wall, 'received_timestamp': wall},
                b'p7a5-mock-owner', wall, bridge.command_frame)
            t = time.perf_counter_ns()
            bridge.receive(command)
            received_end = time.perf_counter_ns()
            bridge.tick()
            tick_end = time.perf_counter_ns()
            if i >= warmup:
                metrics['bridge_receive_callback'].append((received_end - t) / 1e6)
                metrics['bridge_tick_execution'].append((tick_end - received_end) / 1e6)
                if last_start is not None:
                    metrics['bridge_invocation_interval'].append((t - last_start) / 1e6)
            last_start = t
        verify_stationary = bridge.verify_stationary_stop
        bridge.verify_stationary_stop = lambda: verify_stationary(
            sleep=lambda s: setattr(clock, 'seconds', clock.seconds + s))
        shutdown_verified.append(bool(bridge.shutdown(stationary=True)))
        uart_categories.append([x.split(' ', 1)[0] for x in firmware.log])
        final_states.append(bridge.state.value)
        if log:
            log_stats['dropped'] += log.dropped
            before = time.perf_counter_ns(); log.close()
            log_stats['flush_ms'].append((time.perf_counter_ns() - before) / 1e6)
            files = [p for p in Path(directory).glob(f'{log.path.name}*') if p.is_file()]
            log_stats['file_bytes'] += sum(p.stat().st_size for p in files)
            for p in files:
                try: log_stats['writer_rows'] += sum(1 for _ in p.open(encoding='utf-8'))
                except OSError: pass
    return {'metrics': {k: stats(v) for k, v in metrics.items()}, 'uart_command_categories': uart_categories,
            'final_bridge_states': final_states, 'shutdown_verified': shutdown_verified, 'logging': log_stats}

def bench_gate_trace(mode, repetitions, samples, warmup, directory):
    from amr_diagnostics import GateTrace
    metrics, q = [], {'max_queue_depth': 0, 'rotation_ms': [], 'dropped': 0,
                      'flush_ms': [], 'file_bytes': 0, 'writer_rows': 0, 'enqueue_ms': []}
    for rep in range(repetitions):
        log = logger(directory, f'phase7a5-gate-{rep}', q) if mode == 'on' else None
        trace = GateTrace(log) if log else None
        snapshot = {'allowed': True, 'holding': False, 'causes': [], 'task_id': 'p7a5-task',
                    'native_goal_id': 'p7a5-goal', 'command_state': 'missing_new_sample'}
        for i in range(warmup + samples):
            start = time.monotonic_ns()
            t = time.perf_counter_ns()
            if trace: trace.tick(dict(snapshot), None, start)
            end = time.perf_counter_ns()
            if i >= warmup: metrics.append((end - t) / 1e6)
        if log:
            q['dropped'] += log.dropped
            before = time.perf_counter_ns(); log.close(); q['flush_ms'].append((time.perf_counter_ns()-before)/1e6)
            files = [p for p in Path(directory).glob(f'{log.path.name}*') if p.is_file()]
            q['file_bytes'] += sum(p.stat().st_size for p in files)
            for p in files:
                try: q['writer_rows'] += sum(1 for _ in p.open(encoding='utf-8'))
                except OSError: pass
    return {'gate_trace_tick': stats(metrics), 'logging': q}

def bench_scan(mode, repetitions, samples, warmup, directory):
    from types import SimpleNamespace as Obj
    from amr_diagnostics import JsonlDiagnostics
    from amr_navigation_bridge import optional_scan_observer
    q = {'max_queue_depth': 0, 'rotation_ms': [], 'dropped': 0, 'flush_ms': [],
         'file_bytes': 0, 'writer_rows': 0, 'enqueue_ms': []}
    duration, inputs = [], []
    stamp = time.time_ns()
    scan = Obj(header=Obj(stamp=Obj(sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000),
                          frame_id='laser_frame'), scan_time=.1, time_increment=.001,
               range_min=.05, range_max=10., angle_min=-3.14, angle_max=3.14,
               angle_increment=6.28/720, ranges=[1.0] * 720)
    for rep in range(repetitions):
        log = logger(directory, f'phase7a5-scan-{rep}', q) if mode == 'on' else None
        observer = optional_scan_observer(log)
        for i in range(warmup + samples):
            t = time.perf_counter_ns()
            if observer: observer.observe(scan)
            end = time.perf_counter_ns()
            if i >= warmup:
                if observer: duration.append((end - t) / 1e6)
                else: inputs.append((end - t) / 1e6)
        if log:
            q['dropped'] += log.dropped
            before=time.perf_counter_ns(); log.close(); q['flush_ms'].append((time.perf_counter_ns()-before)/1e6)
            files=[p for p in Path(directory).glob(f'{log.path.name}*') if p.is_file()]
            q['file_bytes'] += sum(p.stat().st_size for p in files)
            for p in files:
                try: q['writer_rows'] += sum(1 for _ in p.open(encoding='utf-8'))
                except OSError: pass
    return {'scan_observer_callback': stats(duration) if duration else None,
            'scan_callback_path_without_observer': stats(inputs) if inputs else None, 'logging': q}

def bench_graph(mode, samples):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from amr_navigation_link import endpoint
    if not rclpy.ok(): rclpy.init(args=[])
    query = Node('p7a5_graph_query')
    results = {}
    pubs = []
    try:
        for count in (0, 1, 3, 10):
            topic = f'/phase7a5_graph/p{os.getpid()}/n{count}'
            pubs.clear()
            for i in range(count):
                pub_node = Node(f'p7a5_graph_pub_{i}')
                pubs.append((pub_node, pub_node.create_publisher(String, topic, 1)))
            for _ in range(80):
                rclpy.spin_once(query, timeout_sec=.002)
            times=[]; discovered=[]
            for _ in range(samples):
                t=time.perf_counter_ns()
                result=endpoint(query, topic, 'p7a5_graph_pub_0')
                times.append((time.perf_counter_ns()-t)/1e6)
                discovered.append(bool(result))
            results[str(count)] = {'endpoint_query': stats(times),
                                   'expected_unique_endpoint': (count == 1),
                                   'recognized_expected_endpoint': sum(discovered) > 0}
            for n, _ in pubs: n.destroy_node()
        return results
    finally:
        for n, _ in pubs:
            try: n.destroy_node()
            except Exception: pass
        query.destroy_node()
        rclpy.shutdown()

def micro_logger(mode, count, directory):
    values=[]; q={'max_queue_depth':0,'rotation_ms':[],'dropped':0,'flush_ms':[],'file_bytes':0,'writer_rows':0,'enqueue_ms':[]}
    if mode == 'off':
        sample={'event':'bench','value':42,'label':'x'*32}
        for _ in range(count):
            t=time.perf_counter_ns(); json.dumps(sample,separators=(',',':'),allow_nan=False)
            values.append((time.perf_counter_ns()-t)/1e6)
        return {'json_serialization_microbenchmark':stats(values),'emit_enqueue':None,'logging':q}
    log=logger(directory,'phase7a5-logger',q)
    sample={'value':42,'label':'x'*32}
    for _ in range(count):
        t=time.perf_counter_ns(); log.emit('bench',**sample)
        values.append((time.perf_counter_ns()-t)/1e6)
    q['dropped']=log.dropped
    before=time.perf_counter_ns(); log.close(); q['flush_ms'].append((time.perf_counter_ns()-before)/1e6)
    files=[p for p in Path(directory).glob(f'{log.path.name}*') if p.is_file()]
    q['file_bytes']=sum(p.stat().st_size for p in files)
    for p in files:
        try: q['writer_rows']+=sum(1 for _ in p.open(encoding='utf-8'))
        except OSError: pass
    regular = {'json_serialization_microbenchmark':None,'emit_enqueue':stats(values),'logging':q}
    # Exercise rotation with a 4 KiB test-only threshold; production remains 4 MB.
    rotate_q={'max_queue_depth':0,'rotation_ms':[],'dropped':0,'flush_ms':[],'file_bytes':0,'writer_rows':0,'enqueue_ms':[]}
    rotate=logger(directory,'phase7a5-rotation',rotate_q,max_bytes=4096)
    for i in range(min(count,500)):
        rotate.emit('rotation_bench',index=i,payload='r'*2048)
    rotate_q['dropped']=rotate.dropped
    before=time.perf_counter_ns(); rotate.close(); rotate_q['flush_ms'].append((time.perf_counter_ns()-before)/1e6)
    files=[p for p in Path(directory).glob(f'{rotate.path.name}*') if p.is_file()]
    rotate_q['file_bytes']=sum(p.stat().st_size for p in files)
    for p in files:
        try: rotate_q['writer_rows']+=sum(1 for _ in p.open(encoding='utf-8'))
        except OSError: pass
    regular['rotation_stress']={**rotate_q,'rotation_duration':stats(rotate_q['rotation_ms']),
                                'rotation_count':len(rotate_q['rotation_ms']),
                                'test_max_bytes':4096,'production_max_bytes':4_000_000}
    regular['logging']['dropped'] += rotate_q['dropped']
    return regular

def worker(mode, repetitions, samples, warmup):
    start_cpu=time.process_time_ns(); start_rss=rss_kb()
    with tempfile.TemporaryDirectory(prefix='p7a5-diagnostics-') as directory:
        def mark(stage):
            if os.environ.get('P7A5_VERBOSE') == '1': print(f'[{mode}] {stage}', file=sys.stderr, flush=True)
        mark('bridge')
        bridge=bench_bridge(mode,repetitions,samples,warmup,directory)
        mark('gate trace')
        gate=bench_gate_trace(mode,repetitions,samples,warmup,directory)
        mark('scan observer')
        scan=bench_scan(mode,repetitions,samples,warmup,directory)
        mark('logging microbenchmark')
        direct=micro_logger(mode,repetitions*samples,directory)
        mark('graph inspection')
        graph=bench_graph(mode,samples)
        mark('finish')
        end_rss=rss_kb()
        return {'mode':mode,'repetitions':repetitions,'samples_per_repetition':samples,
                'warmup_samples':warmup,'bridge':bridge,'gate_trace':gate,'scan':scan,
                'logging_microbenchmark':direct,'graph_inspection':graph,
                'process_cpu_ms':(time.process_time_ns()-start_cpu)/1e6,
                'rss_kb_before':start_rss,'rss_kb_after':end_rss,
                'peak_rss_kb':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--samples',type=int,default=1000)
    p.add_argument('--warmup',type=int,default=100)
    p.add_argument('--repetitions',type=int,default=5)
    p.add_argument('--output',type=Path)
    p.add_argument('--worker',choices=('off','on'))
    a=p.parse_args()
    if a.samples < 1 or a.warmup < 0 or a.repetitions < 1: p.error('sample counts must be positive')
    if a.worker:
        print(json.dumps(worker(a.worker,a.repetitions,a.samples,a.warmup),allow_nan=False))
        return
    modes={}
    for mode in ('off','on'):
        env=os.environ.copy()
        env['AMR_DIAGNOSTICS']='1' if mode=='on' else '0'
        env['ROS_LOCALHOST_ONLY']='1'
        env['ROS_DOMAIN_ID']=str(170 + (os.getpid() % 50))
        proc=subprocess.run([sys.executable,'-B',str(Path(__file__).resolve()),
            '--worker',mode,'--samples',str(a.samples),'--warmup',str(a.warmup),
            '--repetitions',str(a.repetitions)],cwd=ROOT,env=env,text=True,
            stdout=subprocess.PIPE,stderr=subprocess.PIPE,check=False)
        if proc.returncode:
            raise SystemExit(f'{mode} benchmark failed ({proc.returncode}):\n{proc.stderr}\n{proc.stdout}')
        modes[mode]=json.loads(proc.stdout)
    control_equal = (modes['off']['bridge']['uart_command_categories'] == modes['on']['bridge']['uart_command_categories']
                     and modes['off']['bridge']['final_bridge_states'] == modes['on']['bridge']['final_bridge_states']
                     and modes['off']['bridge']['shutdown_verified'] == modes['on']['bridge']['shutdown_verified'])
    result={'provenance':'Synthetic benchmark: mock Firmware33/UART, test-only ROS publishers on ROS_LOCALHOST_ONLY=1, diagnostics helper; no hardware.',
            'functional_outputs_equivalent':control_equal,
            'configuration':{'samples':a.samples,'warmup':a.warmup,'repetitions':a.repetitions},'modes':modes}
    payload=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True); a.output.write_text(payload)
    print(payload)

if __name__=='__main__': main()
