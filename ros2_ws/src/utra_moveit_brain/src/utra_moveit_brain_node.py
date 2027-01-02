#!/usr/bin/python3
"""Brain Interface v1. The Jog Panel, never this node, owns execution."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler
import ipaddress
import socket
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args

import brain_protocol as bp
import loopback_http
from moveit_planner import MoveItPlanner, NoPath


KINDS = {path: kind for kind, path in bp.PATHS.items()}


def answer(planner, request):
    kind = request['type']
    if kind == 'hello':
        return bp.reply(request, brain='moveit2-jazzy 1', planner=True, skills={})
    if kind == 'act':
        return bp.reply(request, action={'kind': 'fail', 'reason': 'moveit2 brain plans paths only; no learned skills'})
    if kind == 'end':
        return bp.reply(request)
    try:
        path = planner.plan(request)
    except NoPath as exc:
        return bp.reply(request, ok=False, reason=str(exc)[:bp.MAX_TEXT])
    return bp.reply(request, ok=True, path=path, note=f'moveit2 OMPL, {len(path) - 1} segments')


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    timeout = 5

    def send_json(self, status, message):
        data = bp.encode(message)
        self.send_response(status)
        if status != 200:  # A rejected body may still be on this connection.
            self.send_header('Connection', 'close')
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        self.send_json(405, {'error': 'use POST with a Brain Interface v1 request'})

    def do_POST(self):
        if 'Origin' in self.headers or self.headers.get('Host') not in self.server.hosts:
            return self.send_json(403, {'error': 'loopback spine requests only'})
        if self.path not in KINDS:
            return self.send_json(404, {'error': 'unknown brain path'})
        if self.headers.get_content_type() != 'application/json':
            return self.send_json(415, {'error': 'expected application/json'})
        lengths = self.headers.get_all('Content-Length', [])
        if ('Transfer-Encoding' in self.headers or len(lengths) != 1 or not lengths[0].isdecimal()
                or len(lengths[0]) > 10 or not 0 < int(lengths[0]) <= bp.MAX_BYTES):
            return self.send_json(400, {'error': 'expected one body of at most 1 MiB'})
        try:
            request = bp.check_request(bp.decode(self.rfile.read(int(lengths[0]))), KINDS[self.path])
            reply = answer(self.server.planner, request)
        except (bp.ProtocolError, OverflowError) as exc:
            return self.send_json(400, {'error': f'invalid request: {exc}'})
        self.send_json(200, reply)


class Server(loopback_http.Server):
    def __init__(self, address, port, planner):
        host = str(address)
        if address.version == 6:
            self.address_family = socket.AF_INET6
            host = f'[{address}]'
        self.hosts = {f'{host}:{port}', f'localhost:{port}'}
        if port == 80:
            self.hosts.update((host, 'localhost'))
        self.planner = planner
        super().__init__((str(address), port), Handler)

    def handle_error(self, request, client_address):
        # STOP and pause abandon a pending question without waiting for the result.
        if not isinstance(sys.exc_info()[1], ConnectionError):
            super().handle_error(request, client_address)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8770)
    args = parser.parse_args(remove_ros_args()[1:])
    try:
        address = ipaddress.ip_address('127.0.0.1' if args.host == 'localhost' else args.host)
    except ValueError:
        parser.error('--host must be a loopback IP address or localhost')
    if not address.is_loopback:
        parser.error('--host must be a loopback address')
    if not 1 <= args.port <= 65535:
        parser.error('--port must be between 1 and 65535')

    rclpy.init()
    node = rclpy.create_node('utra_moveit_brain')
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            planner = MoveItPlanner(node, worker)
            with Server(address, args.port, planner) as server:
                node.get_logger().info(f'Brain v{bp.VERSION} on {address}:{args.port} (planning only)')
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                try:
                    rclpy.spin(node)
                finally:
                    server.shutdown()
                    thread.join()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
