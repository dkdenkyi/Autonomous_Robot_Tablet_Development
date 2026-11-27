import time

class FpsCounter:
    def __init__(self, name):
        self.name, self.n, self.t0 = name, 0, time.perf_counter()

    def tick(self):
        self.n += 1
        dt = time.perf_counter() - self.t0
        if dt >= 5:                      # print every 5 s
            print(f"{self.name}: {self.n / dt:.1f} FPS")
            self.n, self.t0 = 0, time.perf_counter()