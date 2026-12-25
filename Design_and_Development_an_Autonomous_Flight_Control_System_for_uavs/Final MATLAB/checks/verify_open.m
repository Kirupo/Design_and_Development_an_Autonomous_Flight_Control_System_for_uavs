function verify_open
% Use only in an isolated MATLAB batch session with an empty workspace.
assert(batchStartupOptionUsed,'Run this test in MATLAB -batch only.')
models={'single_pid','cascade_pid','comparison'};
for z=1:3
    mdl=models{z};
    evalin('base','clearvars');
    load_system(mdl);
    assert(evalin('base','exist(''Kp'',''var'')==1 && exist(''ref'',''var'')==1'));
    assert(isempty(find_system(mdl,'SearchDepth',1,'BlockType','Demux')));
    evalin('base','clearvars');
    set_param(mdl,'SimulationCommand','update');
    o=sim(mdl);
    assert(o.tout(end)==14 && all(isfinite(o.pos1(:))));
    if z<3
        results{z}=[o.pos1 o.rate1 o.thrust1];
    else
        assert(max(abs(results{1}-[o.pos1 o.rate1 o.thrust1]),[],'all')<1e-9);
        assert(max(abs(results{2}-[o.pos2 o.rate2 o.thrust2]),[],'all')<1e-9);
    end
    disp([mdl ' clean load, update and run passed']);
    close_system(mdl,0);
end
end

