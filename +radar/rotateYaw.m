function R = rotateYaw(yaw_deg)
%ROTATEYAW 局部到全局的二维旋转矩阵。
%   yaw=0 时局部 +y 指向全局 +Y；正 yaw 向全局 +X（右）旋转。
assert(isnumeric(yaw_deg) && isscalar(yaw_deg) && isfinite(yaw_deg), ...
    'radar:InvalidYaw', 'yaw_deg 必须是有限实数。');
c = cosd(yaw_deg);
s = sind(yaw_deg);
R = [c s; -s c];
end
