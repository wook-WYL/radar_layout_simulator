function [truth_mm, velocity_mm_s] = trajectory(pathCfg, t_s)
%TRAJECTORY 预设目标轨迹（全局mm）及解析速度；默认在优先走廊内Lissajous运动。
%   pathCfg：cfg.path，字段 center_mm/ampX_mm/ampY_mm/omegaX_rad_s/omegaY_rad_s/
%            phaseX_rad/phaseY_rad。
%   t_s：时间（s），标量。返回真值位置列向量/速度列向量。
c = pathCfg.center_mm(:);
wx = pathCfg.omegaX_rad_s; wy = pathCfg.omegaY_rad_s;
px = wx*t_s + pathCfg.phaseX_rad;
py = wy*t_s + pathCfg.phaseY_rad;
truth_mm = [c(1) + pathCfg.ampX_mm*sin(px); ...
            c(2) + pathCfg.ampY_mm*sin(py)];
velocity_mm_s = [pathCfg.ampX_mm*wx*cos(px); ...
                 pathCfg.ampY_mm*wy*cos(py)];
end
