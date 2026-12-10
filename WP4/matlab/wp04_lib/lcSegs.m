function seg = lcSegs(x0, y0, lc, x_end)
%LCSEGS Segments for a straight road with lane changes (amrSim lcSegs).
%   lc = [x_start length shift; ...] (m), sorted by x_start. The road runs along +x from (x0, y0)
%   to x_end [m]. Output is the flat buildPath vector [x0 y0 0, rows...].
seg = [x0 y0 0];
x = x0;
for i = 1:size(lc, 1)
    if lc(i,1) - x > 1e-9, seg = [seg, 1, lc(i,1) - x, 0, 0]; end %#ok<AGROW>
    seg = [seg, 4, lc(i,2), lc(i,3), 0]; %#ok<AGROW>
    x = lc(i,1) + lc(i,2);
end
if x_end - x > 1e-9, seg = [seg, 1, x_end - x, 0, 0]; end
end
