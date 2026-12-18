function sessionDir = live_imu(varargin)
% Broker-backed entry point: same live orientation viewer, no serial COM access.
% live_imu() connects to local broker port 7101.
if nargin==0
    sessionDir=live_imu_tcp("127.0.0.1",7101);
else
    sessionDir=live_imu_tcp(varargin{:});
end
end
