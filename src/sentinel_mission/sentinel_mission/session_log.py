import csv
import os
import sqlite3
import time

READING_COLUMNS = ('timestamp_utc', 'x_m', 'y_m', 'gas_ppm', 'tether_status', 'tether_out_estimate_m',
                   'battery_mv', 'mission_state')
DETECTION_COLUMNS = ('timestamp_utc', 'x_m', 'y_m', 'peak_gas_ppm', 'samples')
SCHEMA = (
    'CREATE TABLE IF NOT EXISTS readings (timestamp_utc TEXT NOT NULL, x_m REAL NOT NULL, y_m REAL NOT NULL, '
    'gas_ppm REAL, tether_status TEXT NOT NULL, tether_out_estimate_m REAL, battery_mv INTEGER, '
    'mission_state TEXT NOT NULL)',
    'CREATE TABLE IF NOT EXISTS detections (timestamp_utc TEXT NOT NULL, x_m REAL NOT NULL, y_m REAL NOT NULL, '
    'peak_gas_ppm REAL NOT NULL, samples INTEGER NOT NULL)',
    'CREATE TABLE IF NOT EXISTS events (timestamp_utc TEXT NOT NULL, text TEXT NOT NULL)',
)


def utc_now():
    now = time.time()
    return time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime(now)) + '.%03dZ' % int((now % 1) * 1000)


class SessionLog:
    def __init__(self, sessions_directory):
        self.name = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())
        self.directory = os.path.join(os.path.expanduser(sessions_directory), self.name)
        os.makedirs(self.directory)
        self.database = sqlite3.connect(os.path.join(self.directory, 'session.sqlite3'))
        for statement in SCHEMA:
            self.database.execute(statement)
        self.database.commit()
        self.readings_file = open(os.path.join(self.directory, 'readings.csv'), 'w', newline='')
        self.readings_csv = csv.writer(self.readings_file)
        self.readings_csv.writerow(READING_COLUMNS)
        self.detections_file = open(os.path.join(self.directory, 'detections.csv'), 'w', newline='')
        self.detections_csv = csv.writer(self.detections_file)
        self.detections_csv.writerow(DETECTION_COLUMNS)
        self.readings_file.flush()
        self.detections_file.flush()
        self.reading_count = 0

    def map_path_without_extension(self):
        return os.path.join(self.directory, 'map')

    def add_reading(self, row):
        values = (utc_now(), row.x_m, row.y_m, row.gas_ppm, row.tether_status, row.tether_out_m,
                  row.battery_mv, row.state)
        self.database.execute('INSERT INTO readings VALUES (?, ?, ?, ?, ?, ?, ?, ?)', values)
        self.database.commit()
        self.readings_csv.writerow(['' if value is None else value for value in values])
        self.readings_file.flush()
        self.reading_count += 1

    def add_detection(self, detection):
        values = (utc_now(), detection.x_m, detection.y_m, detection.peak_ppm, detection.samples)
        self.database.execute('INSERT INTO detections VALUES (?, ?, ?, ?, ?)', values)
        self.database.commit()
        self.detections_csv.writerow(values)
        self.detections_file.flush()

    def add_event(self, text):
        self.database.execute('INSERT INTO events VALUES (?, ?)', (utc_now(), text))
        self.database.commit()

    def close(self):
        self.database.commit()
        self.database.close()
        self.readings_file.close()
        self.detections_file.close()
