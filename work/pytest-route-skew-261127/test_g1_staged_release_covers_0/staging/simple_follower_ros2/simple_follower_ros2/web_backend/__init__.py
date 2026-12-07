"""Lightweight HTTP/WebSocket backend for the station controller.

The modules in this package deliberately avoid importing ROS.  The aiohttp
adapter (``app``) is the only module that needs the web framework, which keeps
the command bus, status store, and systemd gateway testable offline.
"""
