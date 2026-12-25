% Run in New after adding checks to the MATLAB path.
parameters
assert(abs(Thover-3.67875)<1e-10)
assert(norm(Bmix*Binv-eye(4))<1e-12)
assert(all(k.*Kp.*Kd>Ki))
% Isolated ideal hover plants, starting with altitude.
for n=1:6
    den=[1 k(n)*[Kd(n) Kp(n) Ki(n)]];
    assert(all(real(roots(den))<0))
end
disp('Hover, mixer and six ideal closed-loop plants checked.')
load_system('comparison')
mdl='comparison';
set_param(mdl,'InitFcn','');
files={'single_loop_results','cascade_results'};
for j=1:2
    d=load(fullfile('..','previous','results',[files{j} '.mat']),'R');
    baseline{j}=d.R;
end
for trial=1:16
    ref=zeros(1,6);dist=ref;att_mode=0;t_dist=1;Tsim=14;Iscale=1;gyro_noise=0;
    if trial<=12
        n=mod(trial-1,6)+1;
        att_mode=double(ismember(n,2:4));
        Tsim=7+7*(n>4);
        if trial<=6
            ref(n)=baseline{1}.stepv(n);kind='step';
        else
            dist(n)=baseline{1}.distv(n);Tsim=Tsim+1;kind='dist';
        end
    else
        ref=[1 0 0 pi/18 1 1];dist=[-2 0 0 0 1 1];t_dist=6;
        n=trial-12;kind='comb';scales=[1 1.3 0.7 1];Iscale=scales(n);gyro_noise=.02*(n==4);
    end
    o=sim(mdl);
    for j=1:2
        r=baseline{j}.(kind){n};
        a=[o.get(['pos' num2str(j)]) o.get(['rate' num2str(j)]) o.get(['thrust' num2str(j)])];
        e=max(abs(a-[r.pos r.rate r.T]),[],'all');
        fprintf('%s %d controller %d max error %.4g\n',kind,n,j,e);
        assert(e<1e-7)
    end
end
parameters
set_param([mdl '/Wind switch'],'sw','0')
off=sim(mdl);
set_param([mdl '/Wind switch'],'sw','1')
dist=zeros(1,6);
calm=sim(mdl);
assert(isequal(off.pos1,calm.pos1)&&isequal(off.pos2,calm.pos2))
disp('Wind switch verified.')
close_system(mdl,0)
