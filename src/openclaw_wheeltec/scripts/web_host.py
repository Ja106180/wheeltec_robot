#!/usr/bin/env python
# -*- coding: utf-8 -*-

import os
import rospy
from SimpleHTTPServer import SimpleHTTPRequestHandler
import SocketServer

class MyHandler(SimpleHTTPRequestHandler):
    def log_message(self, format, *args):
        if "Bad request version" in str(args):
            return
        rospy.loginfo(format % args)

    def end_headers(self):
        self.send_header('Access-Control-Allow-Origin', '*')
        SimpleHTTPRequestHandler.end_headers(self)

class ThreadedTCPServer(SocketServer.ThreadingMixIn, SocketServer.TCPServer):
    daemon_threads = True
    allow_reuse_address = True

def start_server():
    rospy.init_node('web_dashboard_host')
    port = rospy.get_param('~port', 8000)

    # Set the working directory to the www folder
    package_path = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    www_path = os.path.join(package_path, 'www')
    os.chdir(www_path)

    httpd = ThreadedTCPServer(("", port), MyHandler)

    rospy.loginfo("Web Dashboard hosting at http://0.0.0.0:%d", port)
    rospy.loginfo("Serving files from: %s", www_path)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        httpd.shutdown()

if __name__ == '__main__':
    start_server()
