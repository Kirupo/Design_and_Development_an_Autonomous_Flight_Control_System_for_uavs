function data = collect_scope_data(mdl)
% Run one model. Record the wires feeding each Scope without saving model edits.
root = fileparts(mfilename('fullpath'));
opened = bdIsLoaded(mdl);
if ~opened
    load_system(fullfile(root,[mdl '.slx']));
end
assert(strcmpi(get_param(mdl,'FileName'),fullfile(root,[mdl '.slx'])), ...
    'Another model with this name is loaded. Close it before exporting.');
assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'),'Stop %s before exporting.',mdl);
dirty = get_param(mdl,'Dirty');

sources = {'Signals'};
if strcmp(mdl,'cascade_pid'), sources{2} = 'Rate pairs'; end
names = cell(numel(sources),6);
for j = 1:numel(sources)
    for i = 1:6
        names{j,i} = sprintf('%s/scopeExport%d_%d',mdl,j,i);
        assert(getSimulinkBlockHandle(names{j,i})==-1,'Export block name is already in use.')
    end
end
restore = onCleanup(@() cleanupModel(mdl,opened,dirty,names));
for j = 1:numel(sources)
    for i = 1:6
        name = sprintf('scopeExport%d_%d',j,i);
        y = 1100+40*(i+6*(j-1));
        h = add_block('built-in/ToWorkspace',[mdl '/' name], ...
            'MakeNameUnique','on','VariableName',name,'SaveFormat','Array', ...
            'MaxDataPoints','inf','Position',[1600 y 1720 y+22]);
        add_line(mdl,sprintf('%s/%d',sources{j},i),[get_param(h,'Name') '/1'],'autorouting','on');
    end
end
% These temporary recording branches should not trigger a model autosave.
if strcmp(dirty,'off'),set_param(mdl,'Dirty','off');end
fprintf('Running %s ...\n',mdl);
o = sim(mdl,'ReturnWorkspaceOutputs','on','SaveTime','on','TimeSaveName','tout');
data.model = mdl;
data.t = o.tout(:);
for i = 1:6
    data.step{i} = o.get(sprintf('trial1_%d',i));
    data.dist{i} = o.get(sprintf('trial2_%d',i));
    data.axes{i} = o.get(sprintf('scopeExport1_%d',i));
    if numel(sources)==2
        data.inner{i} = o.get(sprintf('scopeExport2_%d',i));
    end
end
for i = 1:1+strcmp(mdl,'comparison')
    data.pos{i} = o.get(sprintf('pos%d',i));
    data.thrust{i} = o.get(sprintf('thrust%d',i));
    rates = o.get(sprintf('rate%d',i));
    data.rates{i} = rates(:,2:4)*180/pi;
end
fprintf('Collected %s, %d samples\n',mdl,numel(data.t));

end

function cleanupModel(mdl,opened,dirty,names)
if ~bdIsLoaded(mdl),return,end
if ~opened
    close_system(mdl,0);
    return
end
for k=1:numel(names)
    path=names{k};
    if getSimulinkBlockHandle(path)==-1,continue,end
    ports=get_param(path,'PortHandles');
    line=get_param(ports.Inport(1),'Line');
    if line~=-1
        src=get_param(line,'SrcPortHandle');
        if src~=-1
            source=sprintf('%s/%d',get_param(get_param(src,'Parent'),'Name'),get_param(src,'PortNumber'));
            delete_line(mdl,source,[get_param(path,'Name') '/1']);
        end
    end
    delete_block(path);
end
set_param(mdl,'Dirty',dirty);
end
