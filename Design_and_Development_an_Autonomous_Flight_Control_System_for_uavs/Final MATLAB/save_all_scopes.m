function save_all_scopes(mode,selection)
% SAVE_ALL_SCOPES   Export all three models to diagrams/scopes.
%   save_all_scopes                        use cached runs, run missing ones
%   save_all_scopes('fresh')               simulate all models again
%   save_all_scopes('fresh','single_pid')  update only one model
%   save_all_scopes('cached')              redraw saved data only
% Use 'fresh' after changing parameters, reference blocks or switches.
if nargin < 1, mode = 'auto'; end
if nargin < 2, selection = 'all'; end
mode = validatestring(mode,{'auto','fresh','cached'});
models = {'single_pid','cascade_pid','comparison'};
if ~strcmp(selection,'all'),models={validatestring(selection,models)};end
root = fileparts(mfilename('fullpath'));
dest = fullfile(root,'diagrams','scopes');
cache = fullfile(dest,'data');
if ~isfolder(cache),mkdir(cache);end
for j=1:numel(models)
    model = models{j};
    file = fullfile(cache,[model '.mat']);
    if strcmp(mode,'fresh') || ~isfile(file)
        assert(~strcmp(mode,'cached'),'Missing %s. Use save_all_scopes(''fresh'').',file)
        data = collect_scope_data(model);
        save(file,'data');
    else
        fprintf('Using saved run: %s\n',file);
        saved = load(file,'data'); data = saved.data;
    end
    folder = fullfile(dest,model);
    if ~isfolder(folder),mkdir(folder);end
    assert(strcmp(data.model,model),'Unexpected data file for %s.',model);
    drawModel(data,folder);
    fprintf('Saved plots in %s\n',folder);
end
end

function drawModel(d,folder)
both = strcmp(d.model,'comparison');
if both
    titleText = 'Single and cascade PID'; names = {'Single PID','Cascade PID'};
elseif strcmp(d.model,'single_pid')
    titleText = 'Single PID'; names = {titleText};
else
    titleText = 'Cascade PID'; names = {titleText};
end
titles = {'Z (m)','Roll (deg)','Pitch (deg)','Yaw (deg)','X (m)','Y (m)'};
colors = [0.04 0.35 0.67;0.87 0.31 0.06;0.02 0.52 0.37;0.48 0.22 0.67];
gray = [0.23 0.25 0.30];
t = d.t;
f = figure('Visible','off','Color','w','Position',[50 50 1250 705], ...
    'DefaultAxesFontName','Arial','DefaultAxesFontSize',11, ...
    'DefaultAxesColorOrder',colors,'DefaultLineLineWidth',1.55);
finish = onCleanup(@() close(f));
fields = {'step','dist','axes','inner'};
labels = {'Step response','Disturbance rejection','All axes together','Inner loop'};
files = {'step_response','disturbance_rejection','all_axes_together','inner_loop'};
for k=1:numel(fields)
    if ~isfield(d,fields{k}),continue,end
    clf(f);
    layout = tiledlayout(f,2,3,'Padding','compact','TileSpacing','compact');
    title(layout,[titleText '   |   ' labels{k}],'FontSize',17);
    xlabel(layout,'Time (s)');
    for i=1:6
        a = nexttile(layout);hold(a,'on');
        y = d.(fields{k}){i};
        unit = titles{i};
        if k==4
            units = {'Z speed (m/s)','Roll rate (deg/s)','Pitch rate (deg/s)', ...
                'Yaw rate (deg/s)','X speed (m/s)','Y speed (m/s)'};
            unit = units{i};
        end
        if k==2
            for h=1:numel(names)
                plot(a,t,y(:,h),'Color',colors(h,:),'DisplayName',names{h});
            end
        elseif k==3 && both && ismember(i,[2 3])
            for h=1:2
                plot(a,t,y(:,2*h),'Color',colors(h,:),'DisplayName',names{h});
                plot(a,t,y(:,2*h-1),'--','Color',colors(h,:),'LineWidth',1.1,...
                    'DisplayName',[names{h} ' target']);
            end
        else
            for h=1:numel(names)
                plot(a,t,y(:,h+1),'Color',colors(h,:),'DisplayName',names{h});
            end
            plot(a,t,y(:,1),'--','Color',gray,'LineWidth',1.1,'DisplayName','Target');
        end
        styleAxis(a);title(a,unit);
        xlim(a,[t(1) t(end)]);
        if i==1 || (both && k==3 && i==2)
            legend(a,'show','Location','best','FontSize',8,'Box','off');
        end
    end
    output(f,folder,files{k});
end
for k=1:2
    clf(f);
    layout=tiledlayout(f,numel(names),1,'Padding','compact','TileSpacing','compact');
    if k==1
        series=d.thrust; labels={'T1','T2','T3','T4'};unit='Thrust (N)';
        caption='Motor thrust';file='motor_thrust';
    else
        series=d.rates;labels={'p','q','r'};unit='Angular rate (deg/s)';
        caption='Angular rates';file='angular_rates';
    end
    for h=1:numel(names)
        a=nexttile(layout);plot(a,t,series{h});styleAxis(a);
        title(a,[names{h} '   |   ' caption]);ylabel(a,unit);
        xlim(a,[t(1) t(end)]);legend(a,labels,'Location','best','Box','off');
        if both
            xlabel(a,'Time (s)');
            output(a,folder,[lower(strrep(names{h},' ','_')) '_' file]);
        end
    end
    if ~both,xlabel(layout,'Time (s)');end
    output(f,folder,file);
end
for dim=2:3
    clf(f);a=axes('Parent',f);hold(a,'on');
    for h=1:numel(names)
        p=d.pos{h};lineStyle='-';if h==2,lineStyle='--';end
        if dim==2
            plot(a,p(:,5),p(:,6),lineStyle,'Color',colors(h,:));
        else
            plot3(a,p(:,5),p(:,6),p(:,1),lineStyle,'Color',colors(h,:));
        end
    end
    xlabel(a,'X (m)');ylabel(a,'Y (m)');axis(a,'equal');styleAxis(a);
    if dim==3
        view(a,35,24);zlabel(a,'Z (m)');file='flight_path_3d';caption='3D flight path';
    else
        file='xy_path';caption='XY path';
    end
    title(a,[titleText '   |   ' caption]);
    legend(a,names,'Location','best','Box','off');output(f,folder,file);
    if both && dim==2
        for h=1:2
            cla(a);p=d.pos{h};plot(a,p(:,5),p(:,6),'Color',colors(h,:));
            legend(a,'off');title(a,[names{h} '   |   XY path']);
            output(f,folder,[lower(strrep(names{h},' ','_')) '_xy_path']);
        end
    end
end
end

function styleAxis(a)
grid(a,'on');box(a,'off');a.GridAlpha=0.16;a.TickDir='out';
end

function output(obj,folder,name)
exportgraphics(obj,fullfile(folder,[name '.png']),'Resolution',180,'BackgroundColor','white');
end

