"""Where this desk's links are: the board's port and rate, this host's own address, the model's server."""

#: The debug probe's serial port on the bench, and the one rate of the board's three (DEV_UART_BAUD), baud.
PORT, BAUD = 'COM4', 115200
#: This host by its address and its name, and every way to write it.
LOOPBACK, LOCALHOST = '127.0.0.1', 'localhost'
LOCAL = frozenset((LOCALHOST, LOOPBACK, '::1'))
#: Where ollama answers on this desk: its own default port.
OLLAMA = 'http://%s:11434' % LOOPBACK
