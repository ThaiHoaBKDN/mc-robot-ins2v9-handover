function slBusOut = QuaternionStamped(msgIn, slBusOut, varargin)
%#codegen
%   Copyright 2021-2022 The MathWorks, Inc.
    currentlength = length(slBusOut.header);
    for iter=1:currentlength
        slBusOut.header(iter) = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header(iter),slBusOut(1).header(iter),varargin{:});
    end
    slBusOut.header = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header,slBusOut(1).header,varargin{:});
    currentlength = length(slBusOut.quaternion);
    for iter=1:currentlength
        slBusOut.quaternion(iter) = bus_conv_fcns.ros2.msgToBus.geometry_msgs.Quaternion(msgIn.quaternion(iter),slBusOut(1).quaternion(iter),varargin{:});
    end
    slBusOut.quaternion = bus_conv_fcns.ros2.msgToBus.geometry_msgs.Quaternion(msgIn.quaternion,slBusOut(1).quaternion,varargin{:});
end
