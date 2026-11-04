import os
import select
import sys
import termios
import tty


class KeyboardReader:
    """Read individual keyboard characters without blocking."""

    def __init__(self):
        self.fd = sys.stdin.fileno()

        if not os.isatty(self.fd):
            raise RuntimeError(
                "Keyboard input requires an interactive terminal")

        self.original_settings = termios.tcgetattr(self.fd)
        self.restored = False

        tty.setcbreak(self.fd)

    def read_key(self):
        """Return a pressed key, or None if no key is available."""

        readable, _, _ = select.select([self.fd], [], [], 0.0)

        if readable:
            data = os.read(self.fd, 1)
            return data.decode("utf-8", errors="ignore") if data else None

        return None

    def restore(self):
        """Restore the original terminal settings."""

        if not self.restored:
            termios.tcsetattr(
                self.fd,
                termios.TCSADRAIN,
                self.original_settings
            )
            self.restored = True
