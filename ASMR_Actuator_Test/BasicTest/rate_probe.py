import can, time
for rate in (500000, 250000, 125000, 1000000, 100000):
    bus = can.Bus(interface="slcan", channel="COM8", bitrate=rate)
    ids = {}
    t0 = time.time()
    while time.time() - t0 < 3:
        m = bus.recv(0.3)
        if m is not None:
            ids[m.arbitration_id] = ids.get(m.arbitration_id, 0) + 1
    bus.shutdown()
    print(rate, {hex(k): v for k, v in sorted(ids.items())})
