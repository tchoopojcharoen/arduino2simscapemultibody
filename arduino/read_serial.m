
port = "/dev/ttyACM0"; % Change this if necessary
baudRate = 57600; % Ensure this matches your Arduino's baud rate

% Create the serial port object
device = serialport(port, baudRate);

% Flush any old data
flush(device);

%%
% Read a line of data from the serial port
data = readline(device)

