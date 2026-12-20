import json,sys
res={}
for x in map(json.loads,open(sys.argv[1])):
    res.setdefault(x["scen"],{}).setdefault(x["var"],{})[str(x["seed"])]=x["k"]
json.dump(res,open(sys.argv[2],"w"))
