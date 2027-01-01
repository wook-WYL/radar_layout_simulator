function tf = satIntersect(polyA, polyB, tol_mm)
%SATINTERSECT 分离轴定理（SAT）判断两个凸多边形是否相交或接触。
%   polyA/polyB：Nx2、Mx2 顶点，按边界顺序排列。tol_mm 内的接触判为相交。
if nargin < 3
    tol_mm = 1e-9;
end
assert(isnumeric(polyA) && isnumeric(polyB) && size(polyA,2) == 2 && size(polyB,2) == 2, ...
    'radar:InvalidPolygon', '多边形必须是 Nx2 数值矩阵。');
assert(size(polyA,1) >= 3 && size(polyB,1) >= 3, 'radar:InvalidPolygon', ...
    '多边形至少需要 3 个顶点。');
assert(all(isfinite(polyA(:))) && all(isfinite(polyB(:))) && tol_mm >= 0, ...
    'radar:InvalidPolygon', '顶点必须有限，tol_mm 必须非负。');

tf = true;
polys = {polyA, polyB};
for k = 1:2
    poly = polys{k};
    n = size(poly,1);
    for i = 1:n
        j = mod(i,n) + 1;
        edge = poly(j,:) - poly(i,:);
        normal = [-edge(2), edge(1)];
        normNormal = hypot(normal(1), normal(2));
        if normNormal < eps(max(1, max(abs(poly(:)))))
            continue; % 退化边不提供分离轴
        end
        axisVec = (normal / normNormal).';
        projA = polyA * axisVec;
        projB = polyB * axisVec;
        if max(projA) < min(projB) - tol_mm || max(projB) < min(projA) - tol_mm
            tf = false;
            return;
        end
    end
end
end
