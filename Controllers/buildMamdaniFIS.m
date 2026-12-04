function fis = buildMamdaniFIS(p,exportFile)
% BUILDMAMDANIFIS Build a Type-1 Mamdani Fuzzy PD controller.
% This self-contained implementation is used even without Fuzzy Logic Toolbox.
% If the toolbox is installed, a native mamfis object is also exported.
if nargin<1 || isempty(p), p=defaultParameters(); end
if nargin<2 || isempty(exportFile)
    exportFile=fullfile(fileparts(fileparts(mfilename('fullpath'))),'Controllers','Mamdani_Fuzzy_PD.fis');
end
labels={'NB','NM','NS','ZE','PS','PM','PB'};
centers=-1:1/3:1; halfWidth=(1/3)*p.fuzzy.mfWidthScale;
params={[-1 -1 min(1,-1+halfWidth) min(1,-1+2*halfWidth)], ...
    [max(-1,centers(2)-halfWidth) centers(2) min(1,centers(2)+halfWidth)], ...
    [max(-1,centers(3)-halfWidth) centers(3) min(1,centers(3)+halfWidth)], ...
    [max(-1,centers(4)-halfWidth) centers(4) min(1,centers(4)+halfWidth)], ...
    [max(-1,centers(5)-halfWidth) centers(5) min(1,centers(5)+halfWidth)], ...
    [max(-1,centers(6)-halfWidth) centers(6) min(1,centers(6)+halfWidth)], ...
    [max(-1,1-2*halfWidth) max(-1,1-halfWidth) 1 1]};
types={'trapmf','trimf','trimf','trimf','trimf','trimf','trapmf'};
[rules,ruleNames]=fuzzyRuleBase();
fis.type='mamdani'; fis.name='ReactionWheel_FuzzyPD';
fis.andMethod='min'; fis.orMethod='max'; fis.implication='min';
fis.aggregation='max'; fis.defuzzification='centroid';
fis.labels=labels; fis.mfTypes=types; fis.mfParams=params;
fis.ruleMatrix=rules; fis.ruleNames=ruleNames;
fis.inputRange=p.fuzzy.inputRange; fis.outputRange=p.fuzzy.outputRange;
fis.inputGrid=linspace(-1,1,p.fuzzy.numSurfacePoints);
fis.outputGrid=linspace(-1,1,p.fuzzy.numOutputPoints);
fis.inputMF=zeros(7,numel(fis.inputGrid));
fis.outputMF=zeros(7,numel(fis.outputGrid));
for k=1:7
    fis.inputMF(k,:)=membership(fis.inputGrid,types{k},params{k});
    fis.outputMF(k,:)=membership(fis.outputGrid,types{k},params{k});
end
fis.surface=zeros(numel(fis.inputGrid));
for ie=1:numel(fis.inputGrid)
    for id=1:numel(fis.inputGrid)
        agg=zeros(size(fis.outputGrid));
        for r=1:7
            for c=1:7
                firing=min(fis.inputMF(r,ie),fis.inputMF(c,id));
                outSet=rules(r,c);
                agg=max(agg,min(firing,fis.outputMF(outSet,:)));
            end
        end
        area=sum(agg);
        if area>eps
            fis.surface(ie,id)=sum(fis.outputGrid.*agg)/area;
        else
            fis.surface(ie,id)=0;
        end
    end
end
fis.nativeAvailable=license('test','Fuzzy_Toolbox') && exist('mamfis','file')==2;
fis.native=[];
if fis.nativeAvailable
    try
        native=mamfis('Name',fis.name,'AndMethod','min','OrMethod','max', ...
            'ImplicationMethod','min','AggregationMethod','max','DefuzzificationMethod','centroid');
        native=addInput(native,[-1 1],'Name','E');
        native=addInput(native,[-1 1],'Name','D');
        native=addOutput(native,[-1 1],'Name','U');
        for k=1:7
            native=addMF(native,'E',types{k},params{k},'Name',labels{k});
            native=addMF(native,'D',types{k},params{k},'Name',labels{k});
            native=addMF(native,'U',types{k},params{k},'Name',labels{k});
        end
        ruleList=zeros(49,5); n=0;
        for r=1:7
            for c=1:7
                n=n+1; ruleList(n,:)=[r c rules(r,c) 1 1];
            end
        end
        native=addRule(native,ruleList);
        fis.native=native;
        writeFIS(native,exportFile);
    catch ME
        warning('Could not export native FIS through toolbox (%s). Writing compatible text FIS.',ME.message);
        writeLegacyFIS(exportFile,labels,types,params,rules);
    end
else
    writeLegacyFIS(exportFile,labels,types,params,rules);
end
fis.exportFile=exportFile;
end

function mu=membership(x,type,par)
mu=zeros(size(x));
if strcmp(type,'trimf')
    a=par(1); b=par(2); c=par(3);
    if b>a, k=x>a & x<b; mu(k)=(x(k)-a)/(b-a); end
    if c>b, k=x>=b & x<c; mu(k)=(c-x(k))/(c-b); end
    mu(x==b)=1;
else
    a=par(1); b=par(2); c=par(3); d=par(4);
    if b>a, k=x>a & x<b; mu(k)=(x(k)-a)/(b-a); end
    mu(x>=b & x<=c)=1;
    if d>c, k=x>c & x<d; mu(k)=(d-x(k))/(d-c); end
    if a==b, mu(x>=a & x<=c)=1; end
    if c==d, mu(x>=c)=1; end
end
mu=max(0,min(1,mu));
end

function writeLegacyFIS(path,labels,types,params,rules)
f=fopen(path,'w'); assert(f>=0,'Cannot write FIS file: %s',path);
cl=onCleanup(@()fclose(f)); %#ok<NASGU>
fprintf(f,"[System]\nName='ReactionWheel_FuzzyPD'\nType='mamdani'\nVersion=2.0\nNumInputs=2\nNumOutputs=1\nNumRules=49\nAndMethod='min'\nOrMethod='max'\nImpMethod='min'\nAggMethod='max'\nDefuzzMethod='centroid'\n");
for input=1:2
    if input==1, inName='E'; else, inName='D'; end
    fprintf(f,"\n[Input%d]\nName='%s'\nRange=[-1 1]\nNumMFs=7\n",input,inName);
    for k=1:7
        fprintf(f,"MF%d='%s':'%s',[",k,labels{k},types{k});
        fprintf(f,' %.8g',params{k}); fprintf(f,']\n');
    end
end
fprintf(f,"\n[Output1]\nName='U'\nRange=[-1 1]\nNumMFs=7\n");
for k=1:7
    fprintf(f,"MF%d='%s':'%s',[",k,labels{k},types{k});
    fprintf(f,' %.8g',params{k}); fprintf(f,']\n');
end
fprintf(f,'\n[Rules]\n');
for r=1:7
    for c=1:7
        fprintf(f,'%d %d, %d (1) : 1\n',r,c,rules(r,c));
    end
end
end
