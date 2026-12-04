from controller import Robot
r = Robot()
for i in range(r.getNumberOfDevices()):
    print('device:', r.getDeviceByIndex(i).getName())
cam = r.getDevice('camera')
if cam is not None:
    print('camera size:', cam.getWidth(), 'x', cam.getHeight(), ' fov:', round(cam.getFov(), 3))
else:
    print('no device named camera')
print('compass:', r.getDevice('compass') is not None)
