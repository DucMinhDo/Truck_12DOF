function y=rate_limit(target,previous,max_step)
%#codegen
d=target-previous;
if d>max_step
    d=max_step;
elseif d<-max_step
    d=-max_step;
end
y=previous+d;
end
