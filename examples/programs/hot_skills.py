"""60 s thermal load for full_omni_6m. Start at field center facing +x.

Use the Skills mode with --motor-temp 45. See docs/hardware.md.
"""

from vexsim.api import delay


def autonomous(bot):
    for half in range(100):
        power = 127 if half % 2 == 0 else -127
        bot.chassis.tank(power, power)
        yield delay(600)
    bot.chassis.tank(0, 0)
