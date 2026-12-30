var NAME = "pc";
var PC_IP = "192.168.3.100";
var PORT = 12345;
var PERIOD_MS = 100;
var connected = false;

function connect() {
    socketOpen(NAME);
    socketWaitConnection(NAME, 5000);
}

socketCreate(NAME, PC_IP, PORT);
socketAddListener(NAME, "connection", function () {
    connected = true;
    message("connected to PC");
});
socketAddListener(NAME, "close", function () {
    connected = false;
    message("disconnected from PC");
});
connect();

while (true) {
    if (connected) {
        var steady = 0;
        if (isSteady()) { steady = 1; }
        socketSendLine(NAME, JSON.stringify({pose: getCurrentPose("tcp"), steady: steady}));
    } else {
        connect();
    }
    sleep(PERIOD_MS);
}
