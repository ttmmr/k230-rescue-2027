import os


def _fix():
    if 'main.py.new' not in os.listdir('/sdcard'):
        return
    try:
        i = 1
        while True:
            p = '/sdcard/main_prev_%d.py' % i
            if p.split('/')[-1] not in os.listdir('/sdcard'):
                break
            i += 1
        os.rename('/sdcard/main.py', p)
        print('BOOTFIX old ->', p)
        os.rename('/sdcard/main.py.new', '/sdcard/main.py')
        print('BOOTFIX new -> main.py', os.stat('/sdcard/main.py')[6])
    except Exception as e:
        print('BOOTERR', e)


_fix()

from ybUtils.YbRGB import YbRGB
strip = YbRGB()
strip.show_rgb((0, 0, 0))
