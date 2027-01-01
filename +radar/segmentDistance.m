function dist = segmentDistance(p, p2, q, q2)
%SEGMENTDISTANCE 两条二维闭线段之间的最短欧氏距离（mm）。
%   基于 Ericson, Real-Time Collision Detection 的夹紧参数解法。
p = p(:).'; p2 = p2(:).'; q = q(:).'; q2 = q2(:).';
assert(numel(p)==2 && numel(p2)==2 && numel(q)==2 && numel(q2)==2, ...
    'radar:InvalidSegment', '每条线段由两个二维端点给出。');
assert(all(isfinite([p p2 q q2])), 'radar:InvalidSegment', '端点必须有限。');

d1 = p2 - p;
d2 = q2 - q;
r = p - q;
a = dot(d1,d1);
e = dot(d2,d2);
f = dot(d2,r);
epsVal = 1e-15;

if a <= epsVal && e <= epsVal
    dist = hypot(r(1), r(2));
    return;
end
if a <= epsVal
    sv = 0;
    tv = min(max(f / e, 0), 1);
else
    c = dot(d1,r);
    if e <= epsVal
        tv = 0;
        sv = min(max(-c / a, 0), 1);
    else
        b = dot(d1,d2);
        denom = a*e - b*b;
        if denom > epsVal * a * e
            sv = min(max((b*f - c*e) / denom, 0), 1);
        else
            sv = 0;
        end
        tv = (b*sv + f) / e;
        if tv < 0
            tv = 0;
            sv = min(max(-c / a, 0), 1);
        elseif tv > 1
            tv = 1;
            sv = min(max((b - c) / a, 0), 1);
        end
    end
end
diffVec = (p + sv*d1) - (q + tv*d2);
dist = hypot(diffVec(1), diffVec(2));
end
