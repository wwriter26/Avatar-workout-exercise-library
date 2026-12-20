"""Equipment in the same metric coordinates as the figure. The neutral surfaces never light up."""
from geometry import X,Y,Z,O,v,rotate_y
from motion import SEAT,ROW,ROW_ANKLE,FEMUR,ROLLER,ROW_PULLEY


def dumbbells(m):
    for s in (1,-1):
        m.attach('weight'+str(s))
        m.tube('chrome',-.09*Y,.09*Y,.014)
        for sign in (1,-1):
            axis=sign*Y
            m.tube('steel',axis*.058,axis*.084,.026)
            m.tube('rubber',axis*.072,axis*.137,.081,bevel=.009,steps=8)
            m.tube('frame',axis*.136,axis*.139,.061,steps=8)
            m.tube('rubber',axis*.138,axis*.140,.048,steps=8)
            m.tube('steel',axis*.139,axis*.142,.012)


def bench(m,height,end):
    m.attach('root')
    m.beam('frame',v(-.19,0,.056),v(end,0,.056),.091,.075)
    for x in (-.152,end-.05):
        for s in (1,-1):
            m.beam('rubber',v(x,s*.215,.04),v(x,s*.29,.04),.11,.08)
        m.beam('frame',v(x,-.25,.045),v(x,.25,.045),.09,.067)
    m.beam('frame',v(-.09,0,.079),v(.02,0,height-.064),.09,.102)
    m.beam('steel',v(.22,0,.082),v(.099,0,height-.065),.054,.066)
    m.beam('rubber',v(-.16,0,height-.066),v(.278,0,height-.066),.327,.033)
    m.beam('pad',v(-.168,0,height-.030),v(.286,0,height-.030),.356,.066,corner=.28)
    m.beam('frame',v(-.17,0,height-.035),v(.28,0,height-.035),.358,.006)


def extension(m):
    bench(m,SEAT-.105,.34)
    m.beam('frame',v(-.113,0,.106),v(-.225,0,1.006),.078,.067)
    m.beam('rubber',v(-.196,0,.642),v(-.259,0,1.081),.264,.039)
    m.beam('pad',v(-.162,0,.636),v(-.224,0,1.09),.307,.069,corner=.3)
    for s in (-1,1):
        side=s*Y
        a=v(.091,s*.242,SEAT-.095)
        m.tube('frame',v(.052,s*.092,.451),a-.133*X,.024)
        m.tube('steel',a-.133*X,a+.103*X,.016)
        m.tube('rubber',a-.09*X,a+.084*X,.019)
        m.tube('chrome',a+.08*X,a+.09*X,.020)
    # One outboard lever leaves the line of the shins visible.
    pivot=v(FEMUR,-.217,SEAT)
    m.beam('frame',v(.186,-.207,.383),pivot,.054,.063)
    m.beam('frame',v(.189,-.22,.394),v(.189,.018,.394),.063,.073)
    m.tube('steel',pivot-Y*.025,pivot+Y*.028,.059)
    m.attach('lever')
    offset=-Y*.242
    m.beam('steel',offset,ROLLER+offset,.04,.045)
    m.tube('rubber',offset-Y*.026,offset+Y*.007,.044)
    m.tube('accent',offset-Y*.033,offset-Y*.023,.028)
    m.tube('steel',offset-Y*.038,offset-Y*.032,.012)
    m.tube('steel',ROLLER-Y*.276,ROLLER+Y*.195,.024)
    m.tube('pad',ROLLER-Y*.18,ROLLER+Y*.18,.078,bevel=.009,steps=36)
    for s in (-1,1):
        m.tube('rubber',ROLLER+s*Y*.169,ROLLER+s*Y*.18,.078)
        m.tube('steel',ROLLER+s*Y*.179,ROLLER+s*Y*.186,.055)


def cable_row(m):
    bench(m,ROW-.106,1.414)
    m.attach('root')
    plate=rotate_y(-62)
    for s in (-1,1):
        # Contact plane is the exact plane of the shoe sole.
        base=ROW_ANKLE+s*.087*Y-.11*plate[:,2]
        m.beam('frame',base-.104*plate[:,0],base+.24*plate[:,0],.154,.04)
        for j in range(7):
            a=base+plate[:,0]*(-.065+.044*j)+plate[:,2]*.019
            m.beam('rubber',a-.065*Y,a+.065*Y,.014,.008,hint=plate[:,0])
    m.beam('frame',v(.89,0,.06),v(.926,0,.285),.117,.083)
    for s in (-1,1):
        y=s*.135
        m.beam('frame',v(1.342,y,.066),v(1.342,y,.886),.043,.065)
        m.tube('steel',v(1.255,s*.064,.105),v(1.255,s*.064,.856),.009)
    m.beam('frame',v(1.102,0,.867),v(1.377,0,.867),.304,.059)
    m.beam('frame',v(1.125,0,.082),v(1.125,0,.574),.094,.065)
    for i in range(6):
        m.beam('rubber',v(1.253,-.105,.115+i*.028),v(1.253,.105,.115+i*.028),.114,.024)
    # Pulley guard encloses the cable's changing tangent near the hub.
    c=ROW_PULLEY
    m.tube('rubber',c-.043*Y,c+.043*Y,.074)
    for s in (-1,1):
        m.tube('frame',c+s*.042*Y,c+s*.05*Y,.058)
        m.tube('steel',c+s*.049*Y,c+s*.055*Y,.017)
    m.tube('frame',c+.046*X,v(1.145,0,.867),.018)
    m.attach('stack')
    for i in range(4):
        m.beam('pad',v(1.253,-.105,.283+i*.028),v(1.253,.105,.283+i*.028),.114,.024)
    m.tube('accent',v(1.254,-.112,.311),v(1.254,-.132,.311),.011)
    m.tube('steel',v(1.253,0,.38),v(1.253,0,.613),.014)
    m.attach('handle')
    for s in (-1,1):
        grip=Y*.106*s
        m.tube('steel',grip-.076*Z,grip+.076*Z,.014)
        m.tube('rubber',grip-.061*Z,grip+.061*Z,.016)
        for k in (-1,1):
            m.tube('steel',grip+k*.071*Z,X*.115+k*.007*Z,.013)
    m.tube('steel',X*.082,X*.138,.019)
    m.attach('cable')
    m.tube('chrome',O,Z,.005,steps=10)


def band(m):
    m.attach('band')
    m.beam('band',-Y,Y,.035,.006,hint=Z)
    for s in (-1,1):
        m.attach('hand'+str(s))
        # A short free end of ribbon past each fist.
        a=v(.024,-s*.034,-.077)
        b=a+v(.041,-s*.030,.009)
        m.beam('band',a,b,.022,.009,hint=Y)
        m.beam('band',b,b+v(.045,-s*.004,.008),.022,.009,hint=Y)


def assemble(m,key):
    {'extension':extension,'curl':dumbbells,'row':cable_row,'band':band}[key](m)
