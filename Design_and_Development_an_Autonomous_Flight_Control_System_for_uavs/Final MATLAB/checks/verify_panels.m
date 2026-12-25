function verify_panels(j)
names={'single_pid','cascade_pid','comparison'};mdl=names{j};
files={'single_loop_results','cascade_results'};
ids=j;if j==3,ids=[1 2];end
load_system(mdl);
fprintf('Starting %s\n',mdl)
o=sim(mdl);
for k=1:numel(ids)
 d=load(fullfile('..','previous','results',[files{ids(k)} '.mat']),'R');
 r=d.R.comb{1};a=[o.get(['pos' num2str(k)]) o.get(['rate' num2str(k)]) o.get(['thrust' num2str(k)])];
 err=max(abs(a-[r.pos r.rate r.T]),[],'all');
 fprintf('%s %d all axes error %.5g\n',mdl,k,err);
 assert(err<1e-7);
 for kind=1:2
  e=zeros(1,6);
  for i=1:6
   if kind==1,r=d.R.step{i};else,r=d.R.dist{i};end
   v=o.get(sprintf('trial%d_%d',kind,i));
   t=min(size(v,1),size(r.pos,1));u=1;if ismember(i,2:4),u=180/pi;end
   e(i)=max(abs(v(1:t,k+(kind==1))-u*r.pos(1:t,i)));
   if kind==1,assert(max(abs(v(:,1)-u*d.R.stepv(i)))<1e-9);end
  end
  fprintf('Panel %d errors %s\n',kind,mat2str(e,3));assert(all(e<1e-7));
 end
end
close_system(mdl,0);disp('Verified')
end
