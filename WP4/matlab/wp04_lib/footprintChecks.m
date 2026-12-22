function [contacts, collisions] = footprintChecks(Xlog, S)
%FOOTPRINTCHECKS Count tape touches and obstacle collisions (amrSim footprintChecks).
%   Xlog = [x y psi] per sample (true pose). A wheel touches a tape when its contact patch
%   (width wheel_width) overlaps the tape band. Each new touch of one wheel counts 1 point.
%   Only the outer lane borders count; crossing the Task 2 centre line is the lane change itself.
%   collisions = number of new overlaps of the body rectangle with an obstacle box.
g = S.geom;  b = g.track_width;
half = (g.wheel_width + S.tape_width)/2;
contacts = 0;  collisions = 0;
prevTouch = false(2, numel(S.outer_tapes));  prevHit = false(1, size(S.obstacles, 1));
for k = 1:size(Xlog, 1)
    x = Xlog(k,1);  y = Xlog(k,2);  psi = Xlog(k,3);
    yw = [y + b/2*cos(psi); y - b/2*cos(psi)];           % left and right wheel centres
    touch = abs(yw - S.outer_tapes) < half;
    contacts = contacts + nnz(touch & ~prevTouch);  prevTouch = touch;
    c = [g.body_front -g.body_rear -g.body_rear g.body_front; g.body_width/2*[1 1 -1 -1]];
    Rm = [cos(psi) -sin(psi); sin(psi) cos(psi)];  cw = Rm*c + [x; y];   % body corners
    hit = false(1, size(S.obstacles, 1));
    for o = 1:size(S.obstacles, 1)
        ob = S.obstacles(o,:);
        hit(o) = max(cw(1,:)) > ob(1) - ob(3)/2 && min(cw(1,:)) < ob(1) + ob(3)/2 && ...
                 max(cw(2,:)) > ob(2) - ob(4)/2 && min(cw(2,:)) < ob(2) + ob(4)/2;
    end
    collisions = collisions + nnz(hit & ~prevHit);  prevHit = hit;
end
end
