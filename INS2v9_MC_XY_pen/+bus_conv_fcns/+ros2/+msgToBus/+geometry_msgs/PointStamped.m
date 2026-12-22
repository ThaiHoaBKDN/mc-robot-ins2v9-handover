function slBusOut = PointStamped(msgIn, slBusOut, varargin)
%#codegen
%   Copyright 2021-2022 The MathWorks, Inc.
    currentlength = length(slBusOut.header);
    for iter=1:currentlength
        slBusOut.header(iter) = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header(iter),slBusOut(1).header(iter),varargin{:});
    end
    slBusOut.header = bus_conv_fcns.ros2.msgToBus.std_msgs.Header(msgIn.header,slBusOut(1).header,varargin{:});
    currentlength = length(slBusOut.point);
    for iter=1:currentlength
        slBusOut.point(iter) = bus_conv_fcns.ros2.msgToBus.geometry_msgs.Point(msgIn.point(iter),slBusOut(1).point(iter),varargin{:});
    end
    slBusOut.point = bus_conv_fcns.ros2.msgToBus.geometry_msgs.Point(msgIn.point,slBusOut(1).point,varargin{:});
end
