from glob import glob
from setuptools import setup, find_packages

package_name = 'INSIA_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/{}'.format(package_name), glob('launch/*.launch.py')),
        ('share/conf/', glob('conf/*')),
        ('share/test/', glob('test/*'))
    ],
    install_requires=['setuptools', 'PyYAML', 'numpy', 'networkx', 'simple_pid', 'python-can==4.3.1'],
    zip_safe=True,
    maintainer='Alfredo Valle Barrio',
    maintainer_email='alfredo.valle@upm.es',
    description='Paquete de control universal INSIA en Ros2 Foxy',
    license='GPL-3.0-only',
    #tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'can = INSIA_control.DriverNodes.CAN_Node:main',
            'maxon = INSIA_control.DriverNodes.Maxon_Node:main',
            'faulhaber = INSIA_control.DriverNodes.FAULHABER_Node:main',
            'gears_arduino = INSIA_control.DriverNodes.Gears_Arduino_Node:main',
            'canadac = INSIA_control.DriverNodes.CANADAC_Node:main',
            'canadacv3 = INSIA_control.DriverNodes.CANADAC_V3_Node:main',
            'canadac_fake_ack = INSIA_control.DriverNodes.fake_canadac_ack:main',
            'ascod_placa_azul = INSIA_control.DriverNodes.ASCOD_Placa_Azul:main',
            'vehicledecoder_base = INSIA_control.DriverNodes.Vehicle_Node_Base:main',
            'io_card = INSIA_control.DriverNodes.IO_Card:main',
            'test_can = test.test_CAN_node:main',

            'brakeCAN = INSIA_control.DriverNodes.BRAKE_CAN_Node:main',
            'nimbus = INSIA_control.DriverNodes.NIMBUS_Node:main',












            'longitudinal_control = INSIA_control.HLControl.LongitudinalControl:main',
            'longitudinal_control_PID = INSIA_control.HLControl.LongitudinalControlPID:main',
            'longitudinal_control_simple = INSIA_control.HLControl.LongitudinalControlSimple:main',
            'longitudinal_control_simple_ravo = INSIA_control.HLControl.LongitudinalControlSimpleRavo:main',
            'longitudinal_control_simpleP = INSIA_control.HLControl.LongitudinalControlSimpleP:main',
            

            'longitudinal_control_IA = INSIA_control.HLControl.LongitudinalControlIA:main',
            'lateral_control_PID = INSIA_control.HLControl.LateralControlPID:main',
            'lateral_control_PID_simple = INSIA_control.HLControl.LateralControlPIDSimple:main',
            'lateral_control = INSIA_control.HLControl.LateralControl:main',
            'gears_control = INSIA_control.HLControl.HLGearsControl:main',

            'decision = INSIA_control.Decision.Decision_Node:main',
            'decision_low = INSIA_control.Decision.decision_low:main',
            'decision_simulador = INSIA_control.Decision.decision_simulador:main',

            'pathplanning_basic = INSIA_control.PathPlanning.PathPlanning_Basic:main',

            'driverCAN = INSIA_control.DriverCAN.DriverCAN:main',
            'driverCANServicio = INSIA_control.DriverCAN.DriverCANServicio:main',
            'socketcan_driver = INSIA_control.DriverNodes.socketcan_driver:main',

            'seta_emergencia = INSIA_control.Emergency.seta:main',
        ],
    },
)
