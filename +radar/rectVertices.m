function vertices = rectVertices(pose, P)
%RECTVERTICES 旋转矩形封装的四个全局顶点（4x2，逆时针，不重复首点）。
%   局部 x 为宽度方向，局部 y 为长度方向（正前方），中心为 pose.x/y。
G = radar.poseToGeometry(pose, P);
W = P.packageWidth_mm;
L = P.packageLength_mm;
local = [-W/2 -L/2;
          W/2 -L/2;
          W/2  L/2;
         -W/2  L/2]'; % 2x4
globalPts = G.R * local + G.center_mm;
vertices = globalPts.';
end
