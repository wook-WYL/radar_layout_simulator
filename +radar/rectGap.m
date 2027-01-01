function gap_mm = rectGap(poseA, poseB, P)
%RECTGAP 两个旋转封装矩形之间的精确最小欧氏间隙（mm）。
%   先用 SAT 判相交/接触，相交时返回 0；否则最小距离必在两组边之间，
%   对全部 4x4 条边对做线段最短距离并取最小。不是保守膨胀近似。
A = radar.rectVertices(poseA, P);
B = radar.rectVertices(poseB, P);
if radar.satIntersect(A, B)
    gap_mm = 0;
    return;
end
dMin = inf;
for i = 1:size(A,1)
    i2 = mod(i, size(A,1)) + 1;
    for j = 1:size(B,1)
        j2 = mod(j, size(B,1)) + 1;
        d = radar.segmentDistance(A(i,:), A(i2,:), B(j,:), B(j2,:));
        if d < dMin
            dMin = d;
        end
    end
end
gap_mm = max(0, dMin);
end
