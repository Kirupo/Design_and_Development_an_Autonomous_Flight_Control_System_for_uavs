% Run from New. Compare saved time series without changing any old files.
parameters
models={'single_pid','cascade_pid','comparison'};
files={'single_loop_results','cascade_results'};
for j=1:2
 d=load(fullfile('..','previous','results',[files{j} '.mat']),'R');
 baseline{j}=d.R;
end
for j=1:3
 mdl=models{j};load_system(mdl);
 o=sim(mdl);
 disp(o.who)
 for h=1:1+(j==3)
  r=baseline{min(j,2)*(j<3)+h*(j==3)}.comb{1};
  e=max(abs([o.get(['pos' num2str(h)]) o.get(['rate' num2str(h)]) o.get(['thrust' num2str(h)])]-[r.pos r.rate r.T]),[],'all');
  fprintf('%s %d wind error %.6g\n',mdl,h,e);
 end
 if j==3,out=o;flight_path;print(gcf,'-dpng','-r110','diagrams/paths.png');close(gcf);end;close_system(mdl,0);
end

