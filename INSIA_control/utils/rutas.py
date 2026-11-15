"""Localiza ficheros repartidos entre el nucleo y el paquete del vehiculo."""
import glob
import os


def ruta_diccionario(nombre):
    """Busca un diccionario CAN: primero en el paquete del vehiculo, despues en el nucleo."""
    ws = os.environ['ROS_WS']
    candidatos = sorted(glob.glob(os.path.join(ws, 'src', '*', 'diccionarios', nombre)))
    candidatos.append(os.path.join(ws, 'src', 'INSIA_control', 'INSIA_control', 'diccionarios', nombre))
    for ruta in candidatos:
        if os.path.isfile(ruta):
            return ruta
    raise FileNotFoundError('No encuentro el diccionario ' + nombre + ' en ' + ws +
                            '/src/*/diccionarios ni en INSIA_control/diccionarios')
