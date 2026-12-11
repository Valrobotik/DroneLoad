"""Pilote à la main le robot PULL-E simulé (sim/scripts/robot_sim.py) par son UART, depuis un terminal.

Le robot n'accepte qu'un client : arrêter d'abord le faux ESP32, puis, depuis sim/ :
    docker compose stop esp32
    docker compose exec companion python3 sim/scripts/robot_console.py
    docker compose start esp32          # après

Touches : d (droite), g (gauche), a (arrêt), q (quitter). Les octets reçus du robot s'affichent groupés
(ex. « N x10 »). Option --port pour un autre port (défaut 5610).
"""
import argparse
import select
import socket
import sys
import termios
import tty


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=5610)
    args = parser.parse_args()

    uart = socket.create_connection(('127.0.0.1', args.port), timeout=2)
    uart.setblocking(False)
    print('Connecté au robot. d : droite, g : gauche, a : arrêt, q : quitter', flush=True)
    ancien = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    dernier, nombre = None, 0
    try:
        while True:
            prets, _, _ = select.select([sys.stdin, uart], [], [], 0.5)
            if sys.stdin in prets:
                touche = sys.stdin.read(1).lower()
                if touche == 'q':
                    break
                if touche in 'dga':
                    uart.sendall(touche.upper().encode('ascii'))
                    print(f'\n> {touche.upper()}', flush=True)
                    dernier, nombre = None, 0
            if uart in prets:
                donnees = uart.recv(64)
                if not donnees:
                    print('\nRobot déconnecté (déjà un client ? docker compose stop esp32)')
                    break
                for c in donnees.decode('ascii', errors='replace'):
                    if c == dernier:
                        nombre += 1
                        print(f'\r< {c} x{nombre}   ', end='', flush=True)
                    else:
                        dernier, nombre = c, 1
                        print(f'\n< {c}', end='', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, ancien)
        uart.close()
        print()


if __name__ == '__main__':
    main()
