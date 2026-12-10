function C = c1SetPath(C, segs, P, cfg)
%C1SETPATH New path from the planner: rebuild, find the robot on it, replan the speed from there.
C.path = buildPath(segs, cfg.ds);
if isempty(C.Xp_last)
    C.idx = 1;  v0 = 0;
else
    [~, C.idx] = min((C.path.x - C.Xp_last(1)).^2 + (C.path.y - C.Xp_last(2)).^2);
    v0 = C.v_r_last;
end
[C.v, C.dvds] = profileGen(C.path, P, C.idx, v0);
end
