import sys

import numpy as np
import rosbag2_py


def read_stamps(bag_dir, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    stamps = []
    # finché reader.has_next(): (name, data, t_ns) = reader.read_next()
    while reader.has_next():
        (name, data, t_ns) = reader.read_next()
    # aggiungi t_ns a stamps solo se name == topic
        if name == topic:
            stamps.append(t_ns)
    return np.array(stamps)


def stats(stamps, period_ms):
    # dt in ms = differenze successive di stamps (in ns) / 1e6  -> np.diff
    dt = np.diff(stamps) / 1e6
    missed = np.sum(dt > 1.5 * period_ms)
    # restituisci: media, deviazione standard, 99° percentile (np.percentile), max,
    return np.mean(dt), np.std(dt), np.percentile(dt, 99), np.max(dt), missed
    # numero di dt > 1.5 * period_ms (scadenze perse)
    pass


def main():
    # argomenti da sys.argv: bag_dir, topic, period_ms (float)
    bag_dir = sys.argv[1]
    topic = sys.argv[2]
    period_ms = float(sys.argv[3])
    # stampa: primo istante in secondi con 6 decimali (stamps[0] * 1e-9)
    stamps = read_stamps(bag_dir, topic)
    # poi una riga con i 5 numeri di stats, 3 decimali
    mean, std, p99, mx, missed = stats(stamps, period_ms)
    print(f'first stamp [s]: {stamps[0] * 1e-9:.6f}')
    print(f'mean {mean:.3f}  std {std:.3f}  p99 {p99:.3f}  max {mx:.3f} ms  missed {missed}')
    pass


if __name__ == '__main__':
    main()
