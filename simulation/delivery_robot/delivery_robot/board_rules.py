"""The rules of the ESP32 in Python. The same as rules.h of the real board. No ROS in here."""
PERIOD = 0.02           # seconds between two motor commands
COMMAND_TIMEOUT = 0.2   # seconds without a command before the motors stop
TOP_SPEED, TOP_TURN = 0.3, 1.0
LID_TIME = 0.3          # seconds that the lid must stay closed before the lock shuts
LOCK_TIME = 0.5         # seconds that the lock needs to shut
SLOW = 0.1              # m/s, to move away from a danger
SPEED_UP, BRAKE = 0.5, 1.5
TURN_UP, TURN_BRAKE = 2.0, 4.0
NAMES = ('no command', 'bumper', 'front edge', 'rear edge', 'too close', 'sonar silent', 'box open')
STAYS = {'no command', 'bumper', 'front edge', 'rear edge'}     # until the danger is gone AND a 0 has come
NOT_AHEAD = {'bumper', 'front edge', 'too close', 'sonar silent'}


def limit(value, low, high):
    return max(low, min(high, value))


def allowed(forward, turning, holds):
    """Return the (forward, turning) speeds that the motors may have."""
    if holds & {'no command', 'box open'}:
        return 0.0, 0.0
    if holds:
        return limit(forward, 0.0 if 'rear edge' in holds else -SLOW, 0.0 if holds & NOT_AHEAD else SLOW), 0.0
    return limit(forward, -TOP_SPEED, TOP_SPEED), limit(turning, -TOP_TURN, TOP_TURN)


def ramp(speed, wanted, up, brake):
    """Return the next speed on the way to the wanted one, without a jerk."""
    step = (brake if abs(wanted) < abs(speed) or wanted * speed < 0 else up) * PERIOD
    return speed + limit(wanted - speed, -step, step)


def cut(speed, wanted):
    """Return the next speed when there is danger: braking happens at once."""
    if wanted * speed <= 0:
        return 0.0
    return wanted if abs(wanted) < abs(speed) else speed


class Guard:
    """Remembers what is wrong, and decides how fast the robot may go."""

    def __init__(self):
        self.wanted, self.motion = (0.0, 0.0), (0.0, 0.0)
        self.time = None
        self.sensed, self.stays = {'box open'}, {'no command'}      # open, until lid() finds it shut
        self.shut_it, self.lock_shut, self.lock_time, self.lid_time = True, False, 0.0, None

    def dangers(self, now):
        silent = self.time is None or now - self.time > COMMAND_TIMEOUT
        return self.sensed | ({'no command'} if silent else set())

    def command(self, forward, turning, now):
        self.wanted, self.time = (forward, turning), now
        if forward == 0 and turning == 0:
            self.stays &= self.dangers(now)

    def sense(self, danger, on):
        if on:
            self.sensed.add(danger)
            self.stays |= {danger} & STAYS
        else:
            self.sensed.discard(danger)

    def may_open(self, now):
        """The box never opens while the robot moves or wants to move."""
        if self.motion != (0.0, 0.0):
            return False
        return 'no command' in self.dangers(now) or self.wanted == (0.0, 0.0)

    @property
    def box_open(self):
        """False only when the lid is closed and the lock is shut."""
        return 'box open' in self.sensed

    def box(self, unlock, now):
        """Someone asks to open or to lock the box. Return False if it refuses."""
        if unlock and not self.may_open(now):
            return False
        if unlock or self.box_open:
            self.shut_it = not unlock
        if unlock:
            self.lock_shut = False
            self.sense('box open', True)
        return True

    def lid(self, closed, now):
        """Tell it again and again what the lid switch feels."""
        if not closed:
            if not self.box_open:       # open although it was locked: someone must look
                self.shut_it = False
            self.sense('box open', True)
            self.lid_time = None
            return
        if self.lid_time is None:
            self.lid_time = now
        if not self.shut_it or not self.box_open or now - self.lid_time < LID_TIME:
            return
        if not self.lock_shut:
            self.lock_shut, self.lock_time = True, now
        if now - self.lid_time >= LID_TIME + LOCK_TIME and now - self.lock_time >= LOCK_TIME:
            self.sense('box open', False)

    def update(self, now):
        """Call this every PERIOD. Returns the speeds for the motors."""
        active = self.dangers(now)
        self.stays |= active & STAYS
        holds = active | self.stays
        goal = allowed(*self.wanted, holds)
        forward, turning = self.motion
        if holds - {'no command'}:
            forward, turning = cut(forward, goal[0]), cut(turning, goal[1])
        self.motion = (ramp(forward, goal[0], SPEED_UP, BRAKE), ramp(turning, goal[1], TURN_UP, TURN_BRAKE))
        return self.motion

    def status(self, now):
        active = self.dangers(now)
        names = ['waiting for speed 0' if n == 'no command' and n not in active else n
                 for n in NAMES if n in active | self.stays]
        return ' + '.join(names) or 'ok'
